"""
ESS17-RS Motor-Abstraktionsschicht.

Jede Instanz dieser Klasse repräsentiert einen einzelnen ESS17-RS Motor
an einer bestimmten Modbus-Adresse. Die Klasse bietet High-Level-Methoden
für Positionierung, Geschwindigkeitsfahrt, Homing und Statusabfragen.

Die Motoren führen Trapezrampen intern aus – der Jetson muss nur
Zielwerte, Geschwindigkeit und Rampenzeiten setzen und dann den
Startbefehl senden.

Typischer Ablauf einer Positionsfahrt:
    1. Beschleunigungszeit setzen      (Reg 0x0021)
    2. Verzögerungszeit setzen          (Reg 0x0022)
    3. Geschwindigkeit setzen           (Reg 0x0023)
    4. Zielposition High/Low setzen     (Reg 0x0024/0x0025)
    5. Steuerregister: Start + Modus    (Reg 0x0027)
    6. Status zyklisch abfragen         (Reg 0x0007)
"""

import math
import time
import logging
from typing import Optional, Dict, Any

from modbus_comm import ModbusConnection
from config import (
    REG, CTRL, ALARM_CODES,
    DEFAULT_ACCEL_TIME_MS, DEFAULT_DECEL_TIME_MS, DEFAULT_SPEED_RPM,
    DEFAULT_HOMING_SPEED_RPM, DEFAULT_HOMING_RETURN_RPM, DEFAULT_HOMING_ACCEL_MS,
    angle_to_pulses, pulses_to_angle,
    JOINT_LIMITS_DEG, JOINT_WARNING_DEG,
    JOINT_NAMES, POSITION_TOLERANCE_PULSES,
)

logger = logging.getLogger(__name__)


class ESS17Motor:
    """
    Repräsentiert einen einzelnen ESS17-RS Closed-Loop-Schrittmotor.
    
    Attributes:
        conn: Gemeinsame Modbus-Verbindung (alle Motoren teilen sich den Bus)
        slave_id: Modbus-Adresse dieses Motors (1-6)
        joint_index: Index des Gelenks (0-5)
        name: Menschenlesbarer Name des Gelenks
        is_enabled: Ob der Motor bestromt ist
        is_homed: Ob die Referenzfahrt abgeschlossen ist
    """

    def __init__(self, conn: ModbusConnection, slave_id: int, joint_index: int):
        """
        Args:
            conn: Bestehende ModbusConnection (wird geteilt)
            slave_id: Modbus-Adresse (1-6)
            joint_index: Gelenkindex (0-5), für Übersetzungsberechnung
        """
        self.conn = conn
        self.slave_id = slave_id
        self.joint_index = joint_index
        self.name = JOINT_NAMES[joint_index]
        self.is_enabled = False
        self.is_homed = False
        self.target_pulses: Optional[int] = None
        self._homing_start_pulses: Optional[int] = None
        self._homing_offset_pulses: int = 0

    def __repr__(self):
        return f"ESS17Motor({self.name}, Addr={self.slave_id})"

    # =========================================================================
    # Motor Ein/Aus
    # =========================================================================

    def enable(self):
        """Motor aktivieren (bestromt, hält Position)."""
        self.conn.write_register(self.slave_id, REG.SPECIAL_CMD, REG.CMD_MOTOR_ENABLE)
        self.is_enabled = True
        logger.info(f"{self.name}: Motor aktiviert")

    def disable(self):
        """Motor deaktivieren (stromlos, dreht frei)."""
        self.conn.write_register(self.slave_id, REG.SPECIAL_CMD, REG.CMD_MOTOR_RELEASE)
        self.is_enabled = False
        # Nach einem frei geschalteten Antrieb ist die Referenzkoordinate nicht
        # mehr belastbar: der Arm kann von Hand oder durch Schwerkraft bewegt
        # worden sein.
        self.is_homed = False
        self.target_pulses = None
        logger.info(f"{self.name}: Motor deaktiviert (stromlos)")

    # =========================================================================
    # Status lesen
    # =========================================================================

    def get_status(self) -> Dict[str, Any]:
        """
        Liest den aktuellen Motorstatus.
        
        Returns:
            Dictionary mit:
                - position_pulses: Istposition in Pulsen
                - position_deg: Istposition in Grad (Gelenkwinkel)
                - speed_rpm: Aktuelle Geschwindigkeit
                - error_code: Fehlercode (0 = kein Fehler)
                - error_text: Klartext-Fehlermeldung
                - motion_status: Rohwert des Bewegungsstatusregisters
                - is_moving: Ob der Motor gerade fährt
        """
        pos_pulses = self.conn.read_32bit(self.slave_id, REG.CURRENT_POS_HIGH)
        speed = self.conn.read_register(self.slave_id, REG.CURRENT_SPEED)
        error = self.conn.read_register(self.slave_id, REG.ERROR_CODE)
        motion = self.conn.read_register(self.slave_id, REG.MOTION_STATUS)

        target_error = None
        if self.target_pulses is not None:
            target_error = self.target_pulses - pos_pulses

        return {
            "position_pulses": pos_pulses,
            "position_deg": pulses_to_angle(self.joint_index, pos_pulses),
            "speed_rpm": speed,
            "error_code": error,
            "error_text": ALARM_CODES.get(error, f"Unbekannter Fehler 0x{error:02X}"),
            "motion_status": motion,
            "is_moving": speed != 0,
            "target_pulses": self.target_pulses,
            "target_error_pulses": target_error,
        }

    def get_position_deg(self) -> float:
        """Gibt aktuelle Gelenkposition in Grad zurück."""
        pulses = self.conn.read_32bit(self.slave_id, REG.CURRENT_POS_HIGH)
        return pulses_to_angle(self.joint_index, pulses)

    def get_position_pulses(self) -> int:
        """Gibt aktuelle Position in Motorpulsen zurück."""
        return self.conn.read_32bit(self.slave_id, REG.CURRENT_POS_HIGH)

    def has_alarm(self) -> bool:
        """Prüft ob ein Alarm aktiv ist."""
        error = self.conn.read_register(self.slave_id, REG.ERROR_CODE)
        return error != 0

    def is_in_position(self, tolerance_pulses: int = POSITION_TOLERANCE_PULSES) -> bool:
        """Prüft Zielabweichung, Stillstand und Alarmfreiheit.

        Ein Stillstand allein ist kein Erfolgskriterium: Ein Antrieb kann wegen
        eines Alarms oder eines externen Stopps stehen bleiben, ohne das Ziel
        erreicht zu haben.
        """
        if self.target_pulses is None:
            return False
        if tolerance_pulses < 0:
            raise ValueError("Die Positionstoleranz darf nicht negativ sein.")
        if self.has_alarm():
            return False

        position = self.get_position_pulses()
        speed = self.conn.read_register(self.slave_id, REG.CURRENT_SPEED)
        return speed == 0 and abs(position - self.target_pulses) <= tolerance_pulses

    # =========================================================================
    # Alarm-Behandlung
    # =========================================================================

    def clear_alarm(self):
        """Versucht einen rücksetzbaren Alarm zu löschen."""
        self.conn.write_register(self.slave_id, REG.SPECIAL_CMD, REG.CMD_ALARM_CLEAR)
        logger.info(f"{self.name}: Alarm-Reset gesendet")

    def clear_position(self):
        """Setzt die aktuelle Motorposition auf 0 (Null-Punkt)."""
        self.conn.write_register(self.slave_id, REG.SPECIAL_CMD, REG.CMD_CLEAR_POSITION)
        self.target_pulses = 0
        logger.info(f"{self.name}: Position auf 0 gesetzt")

    # =========================================================================
    # Positionsfahrt
    # =========================================================================

    @staticmethod
    def _require_finite(value: float, name: str) -> float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} muss eine Zahl sein.")
        value = float(value)
        if not math.isfinite(value):
            raise ValueError(f"{name} muss endlich sein.")
        return value

    @staticmethod
    def _require_register_value(value: int, name: str) -> int:
        if isinstance(value, bool) or not isinstance(value, int):
            raise ValueError(f"{name} muss eine ganze Zahl sein.")
        if not 1 <= value <= 0xFFFF:
            raise ValueError(f"{name} muss zwischen 1 und 65535 liegen.")
        return value

    def validate_position_command(
        self,
        target_deg: float,
        speed_rpm: int,
        accel_ms: int,
        decel_ms: int,
        relative: bool = False,
    ) -> int:
        """Validiert einen Positionsbefehl, ohne ihn an den Motor zu senden."""
        target_deg = self._require_finite(target_deg, "Zielwinkel")
        self._require_register_value(speed_rpm, "Geschwindigkeit")
        self._require_register_value(accel_ms, "Beschleunigungszeit")
        self._require_register_value(decel_ms, "Verzögerungszeit")

        if not self.is_enabled:
            raise RuntimeError(f"{self.name}: Motor ist nicht aktiviert.")
        if not relative:
            limits = JOINT_LIMITS_DEG[self.joint_index]
            if target_deg < limits[0] or target_deg > limits[1]:
                raise ValueError(
                    f"{self.name}: Ziel {target_deg:.1f}° außerhalb der "
                    f"Grenzen [{limits[0]:.0f}°, {limits[1]:.0f}°]"
                )

        target_pulses = angle_to_pulses(self.joint_index, target_deg)
        if not -(2**31) <= target_pulses <= 2**31 - 1:
            raise ValueError(f"{self.name}: Zielposition ist außerhalb des 32-Bit-Bereichs.")
        return target_pulses

    def move_to_position(
        self,
        target_deg: float,
        speed_rpm: int = None,
        accel_ms: int = None,
        decel_ms: int = None,
        relative: bool = False,
        interrupt: bool = True,
        wait: bool = False,
        timeout: float = 30.0,
    ):
        """
        Fährt den Motor auf eine Zielposition.
        
        Der Motor führt die Bewegung intern mit Trapezrampe aus.
        
        Args:
            target_deg: Zielwinkel in Grad (Gelenkkoordinaten)
            speed_rpm: Geschwindigkeit in U/min (Motor, nicht Gelenk)
            accel_ms: Beschleunigungszeit in Millisekunden
            decel_ms: Verzögerungszeit in Millisekunden
            relative: True = relative Bewegung, False = absolute Position
            interrupt: True = laufende Bewegung sofort unterbrechen
            wait: True = blockiert bis Ziel erreicht
            timeout: Maximale Wartezeit in Sekunden (nur bei wait=True)
        """
        speed_rpm = DEFAULT_SPEED_RPM if speed_rpm is None else speed_rpm
        accel_ms = DEFAULT_ACCEL_TIME_MS if accel_ms is None else accel_ms
        decel_ms = DEFAULT_DECEL_TIME_MS if decel_ms is None else decel_ms

        target_pulses = self.validate_position_command(
            target_deg, speed_rpm, accel_ms, decel_ms, relative
        )
        if not relative and abs(target_deg) > JOINT_WARNING_DEG:
            logger.warning(
                f"{self.name}: Position {target_deg:.1f}° nahe am Limit!"
            )

        self._issue_position_move(
            target_pulses, speed_rpm, accel_ms, decel_ms,
            relative=relative, interrupt=interrupt,
        )

        logger.info(
            f"{self.name}: Fahre auf {target_deg:.2f}° "
            f"({target_pulses} Pulse, {speed_rpm} rpm, "
            f"Rampe {accel_ms}/{decel_ms} ms)"
        )

        # 4. Optional: Warten bis Ziel erreicht
        if wait:
            self._wait_for_position(timeout)

    def validate_pulse_command(
        self,
        target_pulses: int,
        speed_rpm: int,
        accel_ms: int,
        decel_ms: int,
    ) -> int:
        """Validiert einen absoluten Pulsbefehl für den Bench-Betrieb.

        Diese Ebene kennt absichtlich keine Gelenkgrenzen. Der Aufrufer muss
        eine zur aktuellen Montage passende Bewegungshülle erzwingen.
        """
        if isinstance(target_pulses, bool) or not isinstance(target_pulses, int):
            raise ValueError("Zielposition muss eine ganze Pulszahl sein.")
        if not -(2**31) <= target_pulses <= 2**31 - 1:
            raise ValueError("Zielposition ist außerhalb des 32-Bit-Bereichs.")
        self._require_register_value(speed_rpm, "Geschwindigkeit")
        self._require_register_value(accel_ms, "Beschleunigungszeit")
        self._require_register_value(decel_ms, "Verzögerungszeit")
        if not self.is_enabled:
            raise RuntimeError(f"{self.name}: Motor ist nicht aktiviert.")
        return target_pulses

    def _issue_position_move(
        self,
        target_pulses: int,
        speed_rpm: int,
        accel_ms: int,
        decel_ms: int,
        *,
        relative: bool = False,
        interrupt: bool = True,
    ) -> None:
        if self.has_alarm():
            status = self.get_status()
            raise RuntimeError(
                f"{self.name}: Alarm aktiv! {status['error_text']}. "
                f"Erst clear_alarm() aufrufen."
            )
        absolute_target = target_pulses
        if relative:
            absolute_target = self.get_position_pulses() + target_pulses
        self.conn.write_register(self.slave_id, REG.ACCEL_TIME, accel_ms)
        self.conn.write_register(self.slave_id, REG.DECEL_TIME, decel_ms)
        self.conn.write_register(self.slave_id, REG.POSITION_SPEED, speed_rpm)
        self.conn.write_32bit(self.slave_id, REG.TARGET_POS_HIGH, target_pulses)
        ctrl_bits = CTRL.START_POSITION
        if relative:
            ctrl_bits |= CTRL.RELATIVE_MODE
        if interrupt:
            ctrl_bits |= CTRL.INTERRUPT_MOVE
        self.conn.write_register(self.slave_id, REG.CONTROL, ctrl_bits)
        # Bei Relativfahrt ist das Registerziel ein Delta. Für eine sichere
        # Zielprüfung wird die absolute Erwartung vor dem Start gebildet.
        self.target_pulses = absolute_target

    def move_to_pulses(
        self,
        target_pulses: int,
        speed_rpm: int,
        accel_ms: int = None,
        decel_ms: int = None,
        wait: bool = False,
        timeout: float = 30.0,
    ) -> None:
        """Absolute Pulsfahrt für ein begrenzendes Inbetriebnahme-Tool."""
        accel_ms = DEFAULT_ACCEL_TIME_MS if accel_ms is None else accel_ms
        decel_ms = DEFAULT_DECEL_TIME_MS if decel_ms is None else decel_ms
        self.validate_pulse_command(
            target_pulses, speed_rpm, accel_ms, decel_ms)
        self._issue_position_move(
            target_pulses, speed_rpm, accel_ms, decel_ms,
            relative=False, interrupt=True,
        )
        logger.info(
            f"{self.name}: Bench-Fahrt auf {target_pulses} Pulse "
            f"({speed_rpm} rpm, Rampe {accel_ms}/{decel_ms} ms)"
        )
        if wait:
            self._wait_for_position(timeout)

    def _wait_for_position(self, timeout: float):
        """Wartet bis der Motor die Zielposition erreicht hat."""
        start = time.time()
        # Kurz warten damit der Motor losfahren kann
        time.sleep(0.1)
        while time.time() - start < timeout:
            if self.has_alarm():
                status = self.get_status()
                raise RuntimeError(
                    f"{self.name}: Alarm während Fahrt! {status['error_text']}"
                )
            if self.is_in_position():
                logger.info(f"{self.name}: Zielposition erreicht")
                return
            time.sleep(0.05)
        raise TimeoutError(
            f"{self.name}: Zielposition nicht innerhalb von {timeout}s erreicht"
        )

    # =========================================================================
    # Geschwindigkeitsmodus (Jog)
    # =========================================================================

    def start_velocity(self, speed_rpm: int, accel_ms: int = None, decel_ms: int = None):
        """
        Startet eine kontinuierliche Geschwindigkeitsfahrt (Jog-Modus).
        
        Der Motor dreht mit konstanter Geschwindigkeit bis ein Stop-Befehl
        kommt. Positiver Wert = Vorwärts, negativer Wert = Rückwärts.
        
        Args:
            speed_rpm: Geschwindigkeit in U/min (vorzeichenbehaftet)
            accel_ms: Beschleunigungszeit
            decel_ms: Verzögerungszeit
        """
        accel_ms = DEFAULT_ACCEL_TIME_MS if accel_ms is None else accel_ms
        decel_ms = DEFAULT_DECEL_TIME_MS if decel_ms is None else decel_ms
        self._require_register_value(accel_ms, "Beschleunigungszeit")
        self._require_register_value(decel_ms, "Verzögerungszeit")
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int):
            raise ValueError("Geschwindigkeit muss eine ganze Zahl sein.")
        if speed_rpm == 0 or not -0x8000 <= speed_rpm <= 0x7FFF:
            raise ValueError("Geschwindigkeit muss zwischen -32768 und 32767 liegen, aber nicht 0 sein.")
        if not self.is_enabled:
            raise RuntimeError(f"{self.name}: Motor ist nicht aktiviert.")
        if self.has_alarm():
            status = self.get_status()
            raise RuntimeError(f"{self.name}: Alarm aktiv! {status['error_text']}")

        self.conn.write_register(self.slave_id, REG.JOG_SPEED, speed_rpm & 0xFFFF)
        self.conn.write_register(self.slave_id, REG.JOG_ACCEL_TIME, accel_ms)
        self.conn.write_register(self.slave_id, REG.JOG_DECEL_TIME, decel_ms)
        self.conn.write_register(self.slave_id, REG.CONTROL, CTRL.START_VELOCITY)

        logger.info(f"{self.name}: Geschwindigkeitsfahrt {speed_rpm} rpm")

    # =========================================================================
    # Stop-Befehle
    # =========================================================================

    def stop(self):
        """Normaler Stop mit Bremsrampe."""
        self.conn.write_register(self.slave_id, REG.CONTROL, CTRL.STOP_NORMAL)
        self.target_pulses = None
        logger.info(f"{self.name}: Stop (mit Rampe)")

    def emergency_stop(self):
        """
        Sofort-Stop ohne normale Bremsrampe.
        
        ACHTUNG: Dies ist KEIN Ersatz für einen Hardware-Not-Aus!
        Dieser Befehl ist rein softwareseitig über Modbus.
        """
        self.conn.write_register(self.slave_id, REG.CONTROL, CTRL.STOP_EMERGENCY)
        self.target_pulses = None
        logger.warning(f"{self.name}: EMERGENCY STOP!")

    # =========================================================================
    # Homing (Referenzfahrt)
    # =========================================================================

    def home(
        self,
        mode: int = 0,
        speed_rpm: int = None,
        return_speed_rpm: int = None,
        accel_ms: int = None,
        offset_pulses: int = 0,
        wait: bool = True,
        timeout: float = 60.0,
    ):
        """
        Führt eine Referenzfahrt (Homing) aus.
        
        Der Motor fährt auf den Home-Sensor zu, fährt langsam zurück
        und setzt die Position. Sicherheitshinweis: Nur mit reduzierter
        Geschwindigkeit ausführen!
        
        Args:
            mode: Homing-Modus (abhängig von Sensorverdrahtung, siehe Manual)
            speed_rpm: Suchgeschwindigkeit
            return_speed_rpm: Rückfahrgeschwindigkeit (langsamer, präziser)
            accel_ms: Beschleunigungszeit beim Homing
            offset_pulses: Offset nach Homing (in Motorpulsen)
            wait: Warten bis Homing abgeschlossen
            timeout: Maximale Wartezeit
        """
        speed_rpm = DEFAULT_HOMING_SPEED_RPM if speed_rpm is None else speed_rpm
        return_speed_rpm = DEFAULT_HOMING_RETURN_RPM if return_speed_rpm is None else return_speed_rpm
        accel_ms = DEFAULT_HOMING_ACCEL_MS if accel_ms is None else accel_ms
        self._require_register_value(speed_rpm, "Homing-Geschwindigkeit")
        self._require_register_value(return_speed_rpm, "Homing-Rückfahrgeschwindigkeit")
        self._require_register_value(accel_ms, "Homing-Beschleunigungszeit")

        if not self.is_enabled:
            raise RuntimeError(f"{self.name}: Motor ist nicht aktiviert.")
        if isinstance(mode, bool) or not isinstance(mode, int) or not 0 <= mode <= 0xFFFF:
            raise ValueError("Homing-Modus muss zwischen 0 und 65535 liegen.")
        if isinstance(offset_pulses, bool) or not isinstance(offset_pulses, int):
            raise ValueError("Homing-Offset muss eine ganze Pulszahl sein.")

        self._homing_start_pulses = self.get_position_pulses()
        self._homing_offset_pulses = offset_pulses

        # Homing-Parameter setzen
        self.conn.write_register(self.slave_id, REG.HOMING_MODE, mode)
        self.conn.write_register(self.slave_id, REG.HOMING_SPEED, speed_rpm)
        self.conn.write_register(self.slave_id, REG.HOMING_RETURN_SPD, return_speed_rpm)
        self.conn.write_register(self.slave_id, REG.HOMING_ACCEL_TIME, accel_ms)
        self.conn.write_32bit(self.slave_id, REG.HOME_OFFSET_HIGH, offset_pulses)

        # Homing starten
        self.conn.write_register(self.slave_id, REG.CONTROL, CTRL.START_HOMING)
        logger.info(f"{self.name}: Homing gestartet (Modus {mode}, {speed_rpm} rpm)")

        if wait:
            self._wait_for_homing(timeout)
            self.is_homed = True
            self.target_pulses = offset_pulses

    def _wait_for_homing(self, timeout: float):
        """Wartet auf beobachtete Bewegung und anschließenden Stillstand.

        Ein sofort gelesenes ``speed == 0`` reicht nicht: Dann könnte der
        Startbefehl ignoriert worden sein. Zusätzlich wird geprüft, ob die vom
        Treiber gesetzte Endposition dem konfigurierten Offset entspricht.
        """
        start = time.time()
        initial = self._homing_start_pulses
        if initial is None:
            initial = self.get_position_pulses()
        motion_observed = False
        tolerance = max(POSITION_TOLERANCE_PULSES, 1)
        while time.time() - start < timeout:
            if self.has_alarm():
                status = self.get_status()
                raise RuntimeError(
                    f"{self.name}: Alarm während Homing! {status['error_text']}"
                )
            position = self.get_position_pulses()
            speed = self.conn.read_register(self.slave_id, REG.CURRENT_SPEED)
            if speed != 0 or abs(position - initial) > tolerance:
                motion_observed = True
            if (motion_observed and speed == 0 and
                    abs(position - self._homing_offset_pulses) <= tolerance):
                logger.info(
                    f"{self.name}: Homing abgeschlossen "
                    f"(Position {position} Pulse)"
                )
                return
            time.sleep(0.2)
        detail = "keine Bewegung erkannt" if not motion_observed else (
            f"Endposition nicht am Offset {self._homing_offset_pulses}"
        )
        raise TimeoutError(
            f"{self.name}: Homing nicht sicher bestätigt nach {timeout}s "
            f"({detail})"
        )

    # =========================================================================
    # Parameterspeicherung
    # =========================================================================

    def save_parameters(self):
        """
        Speichert aktuelle Motorparameter dauerhaft im EEPROM.
        Nur bei Bedarf aufrufen – EEPROM hat begrenzte Schreibzyklen!
        """
        self.conn.write_register(self.slave_id, REG.SPECIAL_CMD, REG.CMD_SAVE_PARAMS)
        logger.info(f"{self.name}: Parameter im EEPROM gespeichert")

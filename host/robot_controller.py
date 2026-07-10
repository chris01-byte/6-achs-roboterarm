"""
Roboterarm-Controller v3: Zentrale Steuerung aller 6 ESS17-RS Motoren.

Verbesserungen v3:
    1. Zustandsautomat (State Machine) – formale Zustände statt loser Flags
    2. Achssynchronisation – alle Achsen kommen gleichzeitig an
    3. Geschwindigkeit in °/s (benutzerfreundlich), intern → Motor-RPM
    4. Busy-Flag – verhindert gleichzeitige Bewegungsbefehle
    5. Proportionale Rampenzeit – kurze Wege = kurze Rampen
    6. Kollisionsprüfung vor jeder Bewegung
    7. Reconnect-Logik bei kurzem Verbindungsverlust
    8. Graceful Shutdown (Strg+C / SIGTERM Handler)
    9. Teach-In: Positionen speichern/laden/abspielen

Der Controller verbindet:
    - ModbusConnection (RS485-Kommunikation)
    - 6x ESS17Motor (einzelne Achsen)
    - CollisionChecker (Selbstkollisionsvermeidung)
    - Kinematik (Vorwärts-/Inverse Kinematik)
    - Watchdog-Thread (zyklische Statusüberwachung)

Typischer Ablauf:
    robot = RobotController()
    robot.connect("/dev/ttyUSB0")
    robot.home_all()
    robot.move_joints([0, -30, 45, 0, 0, 0])  # Grad, synchronisiert
    robot.move_to_xyz(0.2, 0.1, 0.15)         # Meter, kartesisch
    robot.disconnect()
"""

import time
import json
import math
import signal
import logging
import threading
from enum import Enum, auto
from pathlib import Path
from typing import List, Optional, Dict

import numpy as np

from modbus_comm import ModbusConnection
from motor import ESS17Motor
from collision import CollisionChecker
from trajectory import calculate_proportional_accel_ms, cartesian_linear_interpolation
from config import (
    JOINT_ADDRESSES, JOINT_NAMES, JOINT_LIMITS_DEG, JOINT_LIMITS_RAD,
    WATCHDOG_INTERVAL_S, POSITION_TOLERANCE_PULSES,
    DEFAULT_ACCEL_TIME_MS, DEFAULT_DECEL_TIME_MS,
    MIN_ACCEL_TIME_MS, MAX_ACCEL_TIME_MS,
    DEFAULT_JOINT_SPEED_DEG_S, TEST_MAX_JOINT_SPEED_DEG_S,
    HOMING_MODES, EXTERNAL_HOMING_INPUT_CONFIRMED, COLLISION_CHECK_ENABLED,
    joint_deg_per_sec_to_motor_rpm,
    angle_to_pulses, pulses_to_angle,
)
from kinematics import inverse_kinematics, forward_kinematics, get_position

logger = logging.getLogger(__name__)


# =============================================================================
# Zustandsautomat
# =============================================================================
class RobotState(Enum):
    """
    Formale Zustände des Roboterarms.

    Zustandsübergänge:
        DISCONNECTED → CONNECTED     (connect)
        CONNECTED    → ENABLING      (enable_all)
        ENABLING     → ENABLED       (alle Motoren bestromt)
        ENABLED      → HOMING        (home_all)
        HOMING       → READY         (Homing abgeschlossen)
        READY        → MOVING        (move_joints / move_to_xyz)
        MOVING       → READY         (Ziel erreicht)
        MOVING       → ERROR         (Alarm / Timeout)
        READY        → ERROR         (Alarm erkannt)
        ERROR        → ENABLED       (clear_error + enable)
        *            → DISCONNECTED  (disconnect)
        *            → STOPPED       (emergency_stop)
        STOPPED      → ENABLED       (enable_all)
    """
    DISCONNECTED = auto()
    CONNECTED = auto()
    ENABLING = auto()
    ENABLED = auto()
    HOMING = auto()
    READY = auto()
    MOVING = auto()
    ERROR = auto()
    STOPPED = auto()


class RobotController:
    """Zentrale Steuerung des 6-Achs-Roboterarms mit formaler State-Machine."""

    def __init__(self):
        self.conn = ModbusConnection()
        self.motors: List[ESS17Motor] = []
        self.collision_checker = CollisionChecker()

        # Zustandsautomat
        self._state = RobotState.DISCONNECTED
        self._state_lock = threading.Lock()

        # Einstellungen
        self.test_mode = True
        self.speed_factor = 0.5
        self.collision_check_enabled = COLLISION_CHECK_ENABLED

        # Busy-Flag
        self._busy = False
        self._busy_lock = threading.Lock()
        self._motion_thread: Optional[threading.Thread] = None
        self._motion_cancelled = threading.Event()

        # Watchdog
        self.watchdog_active = False
        self._watchdog_thread: Optional[threading.Thread] = None
        self._watchdog_stop = threading.Event()

        # Reconnect
        self._reconnect_attempts = 0
        self._max_reconnect_attempts = 3

        # Callbacks für GUI / ROS2
        self.on_status_update = None
        self.on_alarm = None
        self.on_connection_lost = None
        self.on_busy_changed = None
        self.on_state_changed = None

        # Teach-In Speicher
        self._teach_points: Dict[str, List[float]] = {}
        self._teach_file = Path(__file__).parent / "teach_points.json"
        self._load_teach_points()

        # Graceful Shutdown
        self._setup_signal_handlers()

    # =========================================================================
    # Zustandsautomat
    # =========================================================================

    @property
    def state(self) -> RobotState:
        """Aktueller Roboterzustand."""
        return self._state

    def _set_state(self, new_state: RobotState):
        """Setzt neuen Zustand und ruft den Callback auf."""
        old = self._state
        with self._state_lock:
            self._state = new_state
        if new_state != old:
            logger.info(f"Zustand: {old.name} → {new_state.name}")
            if self.on_state_changed:
                self.on_state_changed(old, new_state)

    def _require_state(self, *allowed: RobotState):
        """Prüft ob der aktuelle Zustand für die Operation erlaubt ist."""
        if self._state not in allowed:
            allowed_names = ", ".join(s.name for s in allowed)
            raise RuntimeError(
                f"Operation nicht erlaubt im Zustand '{self._state.name}'. "
                f"Erlaubt: {allowed_names}"
            )

    @property
    def is_connected(self) -> bool:
        return self._state != RobotState.DISCONNECTED

    @property
    def is_homed(self) -> bool:
        return self._state in (RobotState.READY, RobotState.MOVING)

    # =========================================================================
    # Busy-Flag
    # =========================================================================

    def _acquire_busy(self) -> bool:
        """Versucht das Busy-Flag zu setzen. False wenn bereits belegt."""
        with self._busy_lock:
            if self._busy:
                return False
            self._busy = True
        if self.on_busy_changed:
            self.on_busy_changed(True)
        return True

    def _release_busy(self):
        """Gibt das Busy-Flag wieder frei."""
        with self._busy_lock:
            was_busy = self._busy
            self._busy = False
        if was_busy and self.on_busy_changed:
            self.on_busy_changed(False)

    @property
    def is_busy(self) -> bool:
        return self._busy

    # =========================================================================
    # Signal-Handler (Strg+C / SIGTERM)
    # =========================================================================

    def _setup_signal_handlers(self):
        """Registriert Signal-Handler für sauberes Herunterfahren."""
        try:
            signal.signal(signal.SIGINT, self._signal_handler)
            signal.signal(signal.SIGTERM, self._signal_handler)
        except (OSError, ValueError):
            # Funktioniert nicht in allen Thread-Kontexten (z.B. ROS2-Thread)
            pass

    def _signal_handler(self, signum, frame):
        """Bei Strg+C / SIGTERM: Motoren stoppen und sauber beenden."""
        logger.warning(f"Signal {signum} empfangen – stoppe Roboter...")
        try:
            self.emergency_stop_all()
            self.disconnect()
        except Exception:
            pass
        logger.info("Shutdown abgeschlossen.")
        raise SystemExit(0)

    # =========================================================================
    # Verbindung & Reconnect
    # =========================================================================

    def connect(self, port: str = None) -> List[int]:
        """
        Verbindung herstellen, Motoren scannen, Watchdog starten.

        Returns:
            Liste der gefundenen Motor-Adressen
        """
        self.conn.connect(port)
        found = self.conn.scan_bus()
        expected = set(JOINT_ADDRESSES)
        missing = sorted(expected - set(found))
        if missing:
            self.conn.disconnect()
            raise ConnectionError(
                "Nicht alle konfigurierten ESS-RS Antriebe antworten. "
                f"Fehlende Modbus-Adressen: {missing}. "
                "Verkabelung (A+/B-/RGND), Adressen und Baudrate prüfen."
            )

        logger.info(f"Gefundene Motoren: {found}")
        self.motors = []
        for idx, addr in enumerate(JOINT_ADDRESSES):
            motor = ESS17Motor(self.conn, slave_id=addr, joint_index=idx)
            self.motors.append(motor)
            if addr in found:
                logger.info(f"  ✓ {motor.name} (Adresse {addr})")
            else:
                logger.warning(f"  ✗ {motor.name} (Adresse {addr}) NICHT gefunden!")

        self._set_state(RobotState.CONNECTED)
        self._reconnect_attempts = 0
        self.start_watchdog()
        return found

    def disconnect(self):
        """Alle Motoren stoppen, Watchdog beenden, Verbindung trennen."""
        self.stop_watchdog()
        if self._state != RobotState.DISCONNECTED:
            try:
                self.stop_all()
            except Exception:
                pass
        self.conn.disconnect()
        self._set_state(RobotState.DISCONNECTED)
        self._release_busy()
        logger.info("Roboter-Verbindung getrennt")

    def _try_reconnect(self) -> bool:
        """Versucht bei Verbindungsverlust automatisch neu zu verbinden."""
        if self._reconnect_attempts >= self._max_reconnect_attempts:
            return False
        self._reconnect_attempts += 1
        logger.warning(
            f"Reconnect-Versuch {self._reconnect_attempts}/"
            f"{self._max_reconnect_attempts}..."
        )
        try:
            self.conn.disconnect()
            time.sleep(0.5)
            self.conn.connect()
            found = self.conn.scan_bus()
            if set(JOINT_ADDRESSES).issubset(found):
                self._reconnect_attempts = 0
                logger.info("Reconnect erfolgreich!")
                return True
            logger.error(
                "Reconnect unvollständig; fehlende Adressen: "
                f"{sorted(set(JOINT_ADDRESSES) - set(found))}"
            )
        except Exception as e:
            logger.error(f"Reconnect fehlgeschlagen: {e}")
        return False

    # =========================================================================
    # Motor-Verwaltung
    # =========================================================================

    def enable_all(self):
        """Alle Motoren aktivieren (bestromt)."""
        self._require_state(
            RobotState.CONNECTED, RobotState.ENABLED,
            RobotState.STOPPED, RobotState.ERROR,
        )
        self._set_state(RobotState.ENABLING)
        activated = []
        try:
            for motor in self.motors:
                motor.enable()
                activated.append(motor)
        except Exception:
            for motor in reversed(activated):
                try:
                    motor.disable()
                except Exception as cleanup_error:
                    logger.critical(
                        f"Rollback nach Enable-Fehler fehlgeschlagen ({motor.name}): {cleanup_error}"
                    )
            self._set_state(RobotState.ERROR)
            raise
        self._set_state(RobotState.ENABLED)

    def disable_all(self):
        """Alle Motoren deaktivieren (stromlos). ACHTUNG: Arm sackt ab!"""
        self._motion_cancelled.set()
        errors = []
        for motor in self.motors:
            try:
                motor.disable()
            except Exception as error:
                errors.append(f"{motor.name}: {error}")
        self._release_busy()
        if self._state != RobotState.DISCONNECTED:
            self._set_state(RobotState.ERROR if errors else RobotState.CONNECTED)
        if errors:
            raise RuntimeError(
                "Motoren konnten nicht vollständig deaktiviert werden: " + "; ".join(errors)
            )
        logger.warning("Alle Motoren deaktiviert – Arm ist stromlos!")

    def _command_stop_all(self, emergency: bool) -> List[str]:
        """Sendet Stop-Befehle und sammelt Kommunikationsfehler ein."""
        errors = []
        for motor in self.motors:
            try:
                if emergency:
                    motor.emergency_stop()
                else:
                    motor.stop()
            except Exception as error:
                errors.append(f"{motor.name}: {error}")
        return errors

    def stop_all(self):
        """Alle Motoren normal stoppen (mit Bremsrampe)."""
        self._motion_cancelled.set()
        errors = self._command_stop_all(emergency=False)
        self._release_busy()
        if self._state != RobotState.DISCONNECTED:
            if errors:
                self._set_state(RobotState.ERROR)
            elif self._state == RobotState.HOMING:
                self._set_state(RobotState.ENABLED)
            elif self._state == RobotState.MOVING:
                self._set_state(RobotState.READY)
        if errors:
            raise RuntimeError(
                "Normaler Stop nicht für alle Achsen bestätigt: " + "; ".join(errors)
            )

    def emergency_stop_all(self):
        """
        Sofort-Stop ALLER Motoren (ohne Rampe).

        WARNUNG: Kein Ersatz für Hardware-Not-Aus!
        Ignoriert das Busy-Flag – Notaus hat immer Vorrang.
        """
        self._motion_cancelled.set()
        errors = self._command_stop_all(emergency=True)
        self._release_busy()
        if self._state != RobotState.DISCONNECTED:
            self._set_state(RobotState.STOPPED)
        logger.critical(">>> EMERGENCY STOP – Alle Achsen! <<<")
        if errors:
            raise RuntimeError(
                "Software-Notaus nicht an alle Achsen gesendet: " + "; ".join(errors)
            )

    # =========================================================================
    # Homing (Referenzfahrt)
    # =========================================================================

    def home_all(self, sequential: bool = True):
        """
        Referenzfahrt aller Achsen.
        Verwendet den in config.py konfigurierten Homing-Modus pro Achse.

        Args:
            sequential: True = eine Achse nach der anderen (empfohlen)
        """
        self._require_state(RobotState.CONNECTED, RobotState.ENABLED, RobotState.STOPPED)
        if not EXTERNAL_HOMING_INPUT_CONFIRMED:
            raise RuntimeError(
                "Externe Homing-Eingänge sind nicht bestätigt. "
                "Erst die Origin-Funktion am ESS-RS konfigurieren und dann "
                "homing.external_input_confirmed auf true setzen."
            )
        if not self._acquire_busy():
            raise RuntimeError("Roboter ist beschäftigt! Warte bis Bewegung endet.")
        try:
            self._motion_cancelled.clear()
            logger.info("=== HOMING aller Achsen ===")
            self.enable_all()
            self._set_state(RobotState.HOMING)
            time.sleep(0.2)

            if sequential:
                for i, motor in enumerate(self.motors):
                    logger.info(f"Homing {motor.name} (Modus {HOMING_MODES[i]})...")
                    motor.home(mode=HOMING_MODES[i], wait=True)
                    if self._motion_cancelled.is_set():
                        raise RuntimeError("Homing wurde abgebrochen.")
            else:
                for i, motor in enumerate(self.motors):
                    motor.home(mode=HOMING_MODES[i], wait=False)
                for motor in self.motors:
                    motor._wait_for_homing(timeout=60.0)
                    if self._motion_cancelled.is_set():
                        raise RuntimeError("Homing wurde abgebrochen.")
                    motor.is_homed = True
                    motor.target_pulses = 0

            self._set_state(RobotState.READY)
            logger.info("=== HOMING abgeschlossen ===")
        except Exception:
            for motor in self.motors:
                motor.is_homed = False
                motor.target_pulses = None
            if self._state != RobotState.STOPPED:
                self._set_state(
                    RobotState.ENABLED if self._motion_cancelled.is_set() else RobotState.ERROR
                )
            raise
        finally:
            self._release_busy()

    def home_joint(self, joint_index: int):
        """Einzelne Achse referenzieren (0-5)."""
        self._require_state(RobotState.CONNECTED, RobotState.ENABLED, RobotState.STOPPED)
        if not EXTERNAL_HOMING_INPUT_CONFIRMED:
            raise RuntimeError(
                "Externe Homing-Eingänge sind nicht bestätigt. "
                "Die Referenzfahrt wurde nicht gestartet."
            )
        if not isinstance(joint_index, int) or not 0 <= joint_index < len(self.motors):
            raise ValueError(f"Ungültiger Achsindex: {joint_index}")
        if not self._acquire_busy():
            raise RuntimeError("Roboter ist beschäftigt!")
        try:
            self._motion_cancelled.clear()
            self.motors[joint_index].enable()
            self.motors[joint_index].home(mode=HOMING_MODES[joint_index], wait=True)
            if self._motion_cancelled.is_set():
                self.motors[joint_index].is_homed = False
                self.motors[joint_index].target_pulses = None
                raise RuntimeError("Homing wurde abgebrochen.")
        finally:
            self._release_busy()

    # =========================================================================
    # Geschwindigkeitsberechnung & Achssynchronisation
    # =========================================================================

    def _resolve_speed_deg_s(self, speed_deg_s: Optional[float]) -> float:
        """
        Löst die effektive Gelenkgeschwindigkeit auf.
        Testmodus-Limit und Speed-Faktor werden jeweils genau einmal angewandt.
        """
        if speed_deg_s is None:
            speed_deg_s = DEFAULT_JOINT_SPEED_DEG_S
        if isinstance(speed_deg_s, bool) or not isinstance(speed_deg_s, (int, float)):
            raise ValueError("Die Gelenkgeschwindigkeit muss eine Zahl sein.")
        if isinstance(self.speed_factor, bool) or not isinstance(self.speed_factor, (int, float)):
            raise ValueError("Der Geschwindigkeitsfaktor muss eine Zahl sein.")
        if not math.isfinite(speed_deg_s) or speed_deg_s <= 0:
            raise ValueError("Die Gelenkgeschwindigkeit muss positiv und endlich sein.")
        if not math.isfinite(self.speed_factor) or not 0 < self.speed_factor <= 1:
            raise ValueError("Der Geschwindigkeitsfaktor muss im Bereich (0, 1] liegen.")
        speed_deg_s *= self.speed_factor
        if self.test_mode:
            speed_deg_s = min(speed_deg_s, TEST_MAX_JOINT_SPEED_DEG_S)
        return speed_deg_s

    def set_speed_factor(self, speed_factor: float):
        """Setzt einen sicheren Geschwindigkeitsfaktor von 0 bis 100 %."""
        if isinstance(speed_factor, bool) or not isinstance(speed_factor, (int, float)):
            raise ValueError("Der Geschwindigkeitsfaktor muss eine Zahl sein.")
        if not math.isfinite(speed_factor) or not 0 < speed_factor <= 1:
            raise ValueError("Der Geschwindigkeitsfaktor muss im Bereich (0, 1] liegen.")
        self.speed_factor = float(speed_factor)

    def _calculate_synchronized_speeds(
        self,
        current_deg: List[float],
        target_deg: List[float],
        max_speed_deg_s: float,
    ) -> List[int]:
        """
        Berechnet synchronisierte Motor-RPM pro Achse.

        Prinzip: Die Achse mit dem größten Weg fährt mit voller Geschwindigkeit,
        alle anderen werden proportional verlangsamt, sodass alle gleichzeitig
        ankommen.

        Returns:
            Liste mit 6 Motor-RPM-Werten (synchronisiert)
        """
        deltas = [abs(target_deg[i] - current_deg[i]) for i in range(6)]
        max_delta = max(deltas) if max(deltas) > 0.01 else 1.0

        motor_rpms = []
        for i in range(6):
            if deltas[i] < 0.01:
                motor_rpms.append(1)
            else:
                joint_speed = max_speed_deg_s * (deltas[i] / max_delta)
                rpm = joint_deg_per_sec_to_motor_rpm(i, joint_speed)
                motor_rpms.append(max(1, rpm))

        logger.debug(
            f"Synchronisation: Wege={[f'{d:.1f}°' for d in deltas]}, RPMs={motor_rpms}"
        )
        return motor_rpms

    def _calculate_proportional_ramp(
        self, current_deg: List[float], target_deg: List[float], speed_deg_s: float,
    ) -> int:
        """
        Berechnet die Rampenzeit proportional zum längsten Weg.
        Kurze Wege → kurze Rampen, lange Wege → längere Rampen.
        """
        max_delta = max(abs(target_deg[i] - current_deg[i]) for i in range(6))
        return calculate_proportional_accel_ms(
            max_delta, speed_deg_s, DEFAULT_ACCEL_TIME_MS,
            MIN_ACCEL_TIME_MS, MAX_ACCEL_TIME_MS,
        )

    # =========================================================================
    # Kollisionsprüfung
    # =========================================================================

    def _check_move_safe(
        self, current_deg: List[float], target_deg: List[float]
    ) -> None:
        """
        Prüft ob Zielkonfiguration und Pfad dorthin kollisionsfrei sind.
        Wird automatisch vor jeder Bewegung aufgerufen.

        Raises:
            ValueError: Wenn eine Kollision erkannt wird
        """
        if not self.collision_check_enabled:
            return

        # 1. Zielkonfiguration prüfen
        safe, info = self.collision_checker.check_configuration(target_deg)
        if not safe:
            raise ValueError(
                f"KOLLISION in Zielstellung erkannt! {info}\n"
                f"Bewegung wurde NICHT ausgeführt."
            )

        # 2. Pfad prüfen (Start → Ziel). Ohne sichere Istposition darf keine
        # absolute Fahrt beginnen.
        safe, info, t = self.collision_checker.check_path(
            current_deg, target_deg, steps=20
        )
        if not safe:
            raise ValueError(
                f"KOLLISION auf dem Pfad erkannt! {info}\n"
                f"Bewegung wurde NICHT ausgeführt. "
                f"Tipp: Zwischenpositionen verwenden."
            )

    # =========================================================================
    # Gelenkbewegung (synchronisiert)
    # =========================================================================

    def _validate_joint_targets(self, angles_deg: List[float]) -> List[float]:
        if len(angles_deg) != len(self.motors):
            raise ValueError(
                f"Erwartet {len(self.motors)} Winkel, erhalten: {len(angles_deg)}"
            )
        targets = []
        for index, angle in enumerate(angles_deg):
            if isinstance(angle, bool) or not isinstance(angle, (int, float)):
                raise ValueError(f"Winkel für Achse {index} muss eine Zahl sein.")
            if not math.isfinite(angle):
                raise ValueError(f"Winkel für Achse {index} muss endlich sein.")
            targets.append(float(angle))
        return targets

    def _monitor_motion(self, active_indices: tuple[int, ...]):
        """Hält den Zustand bei nichtblockierenden Bewegungen korrekt."""
        try:
            completed = self._wait_all_in_position(active_indices)
            if completed and not self._motion_cancelled.is_set():
                self._set_state(RobotState.READY)
        except Exception as error:
            if not self._motion_cancelled.is_set():
                logger.error(f"Bewegungsüberwachung fehlgeschlagen: {error}")
                self._motion_cancelled.set()
                stop_errors = self._command_stop_all(emergency=False)
                if stop_errors:
                    logger.critical("Stop nach Bewegungsfehler unvollständig: " + "; ".join(stop_errors))
                if self._state != RobotState.DISCONNECTED:
                    self._set_state(RobotState.ERROR)
        finally:
            self._release_busy()

    def _move_targets(
        self,
        angles_deg: List[float],
        active_indices: tuple[int, ...],
        speed_deg_s: Optional[float],
        accel_ms: Optional[int],
        decel_ms: Optional[int],
        wait: bool,
    ):
        self._require_state(RobotState.READY)
        targets = self._validate_joint_targets(angles_deg)
        if not active_indices or any(index < 0 or index >= len(self.motors) for index in active_indices):
            raise ValueError("Ungültige Achsauswahl.")
        if not self._acquire_busy():
            raise RuntimeError("Roboter ist beschäftigt!")

        monitor_started = False
        movement_started = False
        try:
            # Ohne sichere Istwerte gibt es weder eine sichere Synchronisation
            # noch eine belastbare Kollisionspfadprüfung.
            current_deg = self.get_joint_positions_deg()
            if len(current_deg) != len(self.motors):
                raise ConnectionError("Istpositionen sind nicht vollständig verfügbar.")

            self._check_move_safe(current_deg, targets)
            resolved_speed = self._resolve_speed_deg_s(speed_deg_s)
            motor_rpms = self._calculate_synchronized_speeds(
                current_deg, targets, resolved_speed
            )

            if accel_ms is None:
                accel_ms = self._calculate_proportional_ramp(
                    current_deg, targets, resolved_speed
                )
            if decel_ms is None:
                decel_ms = accel_ms

            # Vor dem ersten Start alle Befehle gegen Limits, Parameter und
            # Alarme prüfen. So kann ein Fehler an J6 nicht J1–J5 losfahren lassen.
            for index in active_indices:
                self.motors[index].validate_position_command(
                    targets[index], motor_rpms[index], accel_ms, decel_ms
                )

            self._motion_cancelled.clear()
            self._set_state(RobotState.MOVING)
            for index in active_indices:
                self.motors[index].move_to_position(
                    target_deg=targets[index],
                    speed_rpm=motor_rpms[index],
                    accel_ms=accel_ms,
                    decel_ms=decel_ms,
                    wait=False,
                )
                movement_started = True

            if wait:
                if self._wait_all_in_position(active_indices):
                    self._set_state(RobotState.READY)
            else:
                self._motion_thread = threading.Thread(
                    target=self._monitor_motion,
                    args=(active_indices,),
                    daemon=True,
                    name="robot-motion-monitor",
                )
                self._motion_thread.start()
                monitor_started = True
        except Exception:
            if movement_started:
                self._motion_cancelled.set()
                stop_errors = self._command_stop_all(emergency=False)
                if stop_errors:
                    logger.critical("Stop nach Startfehler unvollständig: " + "; ".join(stop_errors))
                if self._state != RobotState.DISCONNECTED:
                    self._set_state(RobotState.ERROR)
            raise
        finally:
            if not monitor_started:
                self._release_busy()

    def move_joints(
        self,
        angles_deg: List[float],
        speed_deg_s: float = None,
        accel_ms: int = None,
        decel_ms: int = None,
        wait: bool = True,
    ):
        """Fährt alle sechs Gelenke synchronisiert auf Zielwinkel in Grad."""
        self._move_targets(
            angles_deg,
            tuple(range(len(self.motors))),
            speed_deg_s,
            accel_ms,
            decel_ms,
            wait,
        )

    def move_joint(
        self, joint_index: int, angle_deg: float,
        speed_deg_s: float = None, wait: bool = True,
    ):
        """Fährt eine Achse, prüft aber die gesamte Zielkonfiguration."""
        if not isinstance(joint_index, int) or not 0 <= joint_index < len(self.motors):
            raise ValueError(f"Ungültiger Achsindex: {joint_index}")
        self._require_state(RobotState.READY)
        current_deg = self.get_joint_positions_deg()
        targets = list(current_deg)
        targets[joint_index] = angle_deg
        self._move_targets(
            targets,
            (joint_index,),
            speed_deg_s,
            None,
            None,
            wait,
        )

    def _wait_all_in_position(
        self, active_indices: tuple[int, ...], timeout: float = 30.0
    ) -> bool:
        """Wartet auf alarmfreie Zielerreichung der aktiv bewegten Achsen."""
        motors = [self.motors[index] for index in active_indices]
        start = time.time()
        time.sleep(0.1)  # Motoren müssen erst losfahren
        while time.time() - start < timeout:
            if self._motion_cancelled.is_set():
                return False
            for motor in motors:
                if motor.has_alarm():
                    status = motor.get_status()
                    raise RuntimeError(f"Alarm an {motor.name}: {status['error_text']}")
            if all(motor.is_in_position() for motor in motors):
                logger.info("Alle Achsen in Zielposition")
                return True
            time.sleep(0.05)
        raise TimeoutError(f"Nicht alle Achsen in Position nach {timeout}s")

    # =========================================================================
    # Kartesische Bewegung (mit optionaler Linearinterpolation)
    # =========================================================================

    def move_to_xyz(self, x: float, y: float, z: float,
                    rx: float = None, ry: float = None, rz: float = None,
                    linear: bool = False, steps: int = 10,
                    speed_deg_s: float = None, wait: bool = True):
        """
        Fahre den TCP auf eine kartesische Position (in Metern).

        Args:
            x, y, z: Zielposition in Metern
            rx, ry, rz: Zielorientierung als Euler-Winkel in Radiant (optional)
            linear: True = TCP fährt eine gerade Linie (viele IK-Zwischenpunkte)
                    False = direkte Gelenkraumfahrt (schneller)
            steps: Anzahl Zwischenpunkte bei linear=True
            speed_deg_s: Geschwindigkeit
            wait: Warten bis erreicht

        Die Kollisionsprüfung erfolgt automatisch in move_joints().
        """
        self._require_state(RobotState.READY)

        target_orient = None
        if rx is not None and ry is not None and rz is not None:
            target_orient = [rx, ry, rz]

        current_rad = np.array([
            m.get_position_deg() * np.pi / 180.0 for m in self.motors
        ])

        if linear:
            # Kartesische Linearinterpolation: TCP fährt gerade
            current_pos = get_position(current_rad)
            waypoints = cartesian_linear_interpolation(
                current_pos, [x, y, z], steps=steps
            )
            q_prev = current_rad
            for wp in waypoints:
                q = inverse_kinematics(wp, target_orient, q_init=q_prev)
                if q is None:
                    raise ValueError(f"Keine IK-Lösung bei Wegpunkt {wp}")
                self.move_joints(np.degrees(q).tolist(),
                                 speed_deg_s=speed_deg_s, wait=True)
                q_prev = q
        else:
            # Direkte Gelenkraumfahrt
            solution = inverse_kinematics(
                target_pos=[x, y, z], target_orient=target_orient,
                q_init=current_rad,
            )
            if solution is None:
                raise ValueError(
                    f"Keine IK-Lösung für ({x:.3f}, {y:.3f}, {z:.3f}). "
                    f"Position nicht erreichbar."
                )
            angles_deg = np.degrees(solution).tolist()
            logger.info(f"IK-Lösung: {[f'{a:.1f}°' for a in angles_deg]}")
            self.move_joints(angles_deg, speed_deg_s=speed_deg_s, wait=wait)

    def get_tcp_position(self) -> np.ndarray:
        """Aktuelle TCP-Position [x, y, z] in Metern."""
        current_rad = np.array([
            m.get_position_deg() * np.pi / 180.0 for m in self.motors
        ])
        return get_position(current_rad)

    # =========================================================================
    # Teach-In: Positionen speichern/laden/abspielen
    # =========================================================================

    def teach_save(self, name: str):
        """Speichert die aktuelle Gelenkposition unter einem Namen."""
        positions = self.get_joint_positions_deg()
        self._teach_points[name] = positions
        self._save_teach_points()
        logger.info(
            f"Teach-Point '{name}' gespeichert: {[f'{p:.1f}°' for p in positions]}"
        )

    def teach_move(self, name: str, speed_deg_s: float = None, wait: bool = True):
        """Fährt eine gespeicherte Position an."""
        if name not in self._teach_points:
            available = list(self._teach_points.keys())
            raise ValueError(
                f"Teach-Point '{name}' nicht gefunden. Vorhanden: {available}"
            )
        self.move_joints(self._teach_points[name], speed_deg_s=speed_deg_s, wait=wait)

    def teach_list(self) -> Dict[str, List[float]]:
        """Gibt alle gespeicherten Teach-Positionen zurück."""
        return dict(self._teach_points)

    def teach_delete(self, name: str):
        """Löscht eine Teach-Position."""
        if name in self._teach_points:
            del self._teach_points[name]
            self._save_teach_points()

    def teach_play_sequence(self, names: List[str], speed_deg_s: float = None,
                            pause_s: float = 0.5):
        """
        Spielt eine Sequenz von Teach-Positionen nacheinander ab.

        Args:
            names: Liste von Positionsnamen in Reihenfolge
            speed_deg_s: Geschwindigkeit
            pause_s: Pause zwischen den Positionen in Sekunden
        """
        for i, name in enumerate(names):
            logger.info(f"Sequenz [{i+1}/{len(names)}]: → '{name}'")
            self.teach_move(name, speed_deg_s=speed_deg_s, wait=True)
            if i < len(names) - 1:
                time.sleep(pause_s)
        logger.info("Sequenz abgeschlossen")

    def _save_teach_points(self):
        """Speichert Teach-Positionen in einer JSON-Datei."""
        try:
            with open(self._teach_file, 'w', encoding='utf-8') as f:
                json.dump(self._teach_points, f, indent=2, ensure_ascii=False)
        except Exception as e:
            logger.error(f"Teach-Points speichern fehlgeschlagen: {e}")

    def _load_teach_points(self):
        """Lädt Teach-Positionen aus der JSON-Datei."""
        try:
            if self._teach_file.exists():
                with open(self._teach_file, 'r', encoding='utf-8') as f:
                    self._teach_points = json.load(f)
                logger.info(f"{len(self._teach_points)} Teach-Points geladen")
        except Exception as e:
            logger.warning(f"Teach-Points laden fehlgeschlagen: {e}")
            self._teach_points = {}

    # =========================================================================
    # Status
    # =========================================================================

    def get_all_status(self) -> List[dict]:
        """Liest den Status aller 6 Motoren."""
        statuses = []
        for motor in self.motors:
            try:
                statuses.append(motor.get_status())
            except Exception as e:
                statuses.append({"error": str(e)})
        return statuses

    def get_joint_positions_deg(self) -> List[float]:
        """Aktuelle Gelenkwinkel aller 6 Achsen in Grad."""
        return [m.get_position_deg() for m in self.motors]

    def clear_error(self):
        """Versucht Alarme zu löschen und in den ENABLED-Zustand zurückzukehren."""
        self._require_state(RobotState.ERROR, RobotState.STOPPED)
        if not self.conn.connected or len(self.motors) != len(JOINT_ADDRESSES):
            raise ConnectionError("Keine vollständige Verbindung zu allen ESS-RS Antrieben.")
        errors = []
        for motor in self.motors:
            try:
                motor.clear_alarm()
            except Exception as error:
                errors.append(f"{motor.name}: {error}")
        if errors:
            raise RuntimeError("Alarm-Reset nicht an alle Achsen gesendet: " + "; ".join(errors))
        time.sleep(0.2)
        if any(m.has_alarm() for m in self.motors):
            raise RuntimeError("Nicht alle Alarme konnten gelöscht werden!")
        self._set_state(RobotState.ENABLED)
        logger.info("Alarme gelöscht – Zustand: ENABLED")

    # =========================================================================
    # Watchdog
    # =========================================================================

    def start_watchdog(self):
        """Startet die zyklische Statusüberwachung."""
        if self.watchdog_active:
            return
        self._watchdog_stop.clear()
        self._watchdog_thread = threading.Thread(
            target=self._watchdog_loop, daemon=True
        )
        self._watchdog_thread.start()
        self.watchdog_active = True

    def stop_watchdog(self):
        """Stoppt die zyklische Statusüberwachung."""
        self._watchdog_stop.set()
        if self._watchdog_thread:
            self._watchdog_thread.join(timeout=2)
        self.watchdog_active = False

    def _watchdog_loop(self):
        """Watchdog-Hauptschleife: liest zyklisch den Motorstatus."""
        consecutive_errors = 0
        while not self._watchdog_stop.is_set():
            try:
                statuses = self.get_all_status()
                communication_errors = [
                    f"{self.motors[index].name}: {status['error']}"
                    for index, status in enumerate(statuses)
                    if "error" in status
                ]
                if communication_errors:
                    raise ConnectionError("; ".join(communication_errors))
                consecutive_errors = 0
                for i, status in enumerate(statuses):
                    if status.get("error_code", 0) != 0:
                        logger.warning(
                            f"ALARM {self.motors[i].name}: {status['error_text']}"
                        )
                        if self.on_alarm:
                            self.on_alarm(i, status)
                        self._motion_cancelled.set()
                        stop_errors = self._command_stop_all(emergency=False)
                        if stop_errors:
                            logger.critical(
                                "Stop nach Motoralarm unvollständig: " + "; ".join(stop_errors)
                            )
                        self._release_busy()
                        if self._state != RobotState.DISCONNECTED:
                            self._set_state(RobotState.ERROR)
                        self.watchdog_active = False
                        return
                if self.on_status_update:
                    self.on_status_update(statuses)
            except Exception as e:
                consecutive_errors += 1
                logger.error(f"Watchdog-Fehler: {e} ({consecutive_errors}x)")
                if consecutive_errors >= 3:
                    # Reconnect nur mit allen konfigurierten Achsen zulassen.
                    if self._try_reconnect():
                        consecutive_errors = 0
                    else:
                        logger.critical("Watchdog: Verbindung verloren!")
                        self._motion_cancelled.set()
                        self._release_busy()
                        if self._state != RobotState.DISCONNECTED:
                            self._set_state(RobotState.ERROR)
                        if self.on_connection_lost:
                            self.on_connection_lost()
                        self.watchdog_active = False
                        return
            self._watchdog_stop.wait(WATCHDOG_INTERVAL_S)


# =============================================================================
# Beispiel-Nutzung (Standalone, ohne GUI)
# =============================================================================
if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    robot = RobotController()
    try:
        robot.connect()
        robot.home_all()
        robot.move_joints([0, -30, 45, 0, 0, 0])   # Grad, synchronisiert
        state = robot.get_tcp_position()
        print(f"TCP-Position: {state}")
    except KeyboardInterrupt:
        robot.emergency_stop_all()
    finally:
        robot.disconnect()

"""Einzelachsen-Controller für Aufbau, Schmierung und Fehlersuche.

Anders als :class:`robot_controller.RobotController` verlangt dieser
Controller nicht, dass alle sechs Antriebe am Bus vorhanden sind. Jede Session
ist auf genau eine Modbus-Adresse und ein Achsprofil begrenzt. Bewegungen ohne
Homing bleiben zusätzlich innerhalb einer symmetrischen, in Motorumdrehungen
angegebenen Bewegungshülle um die beim Verbinden erfasste Startposition.
"""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Callable, Iterable
from enum import Enum, auto
from typing import Optional

from bus_trace import BusTraceRecorder
from config import (
    DEFAULT_ACCEL_TIME_MS,
    HOMING_MODES,
    JOINT_LIMITS_DEG,
    JOINT_NAMES,
    MOTOR_POSITION_UNITS_PER_REV,
    POSITION_TOLERANCE_PULSES,
    angle_to_pulses,
    pulses_to_angle,
)
from modbus_comm import ModbusConnection
from motor import ESS17Motor


class BenchState(Enum):
    DISCONNECTED = auto()
    CONNECTED = auto()
    ENABLED = auto()
    MOVING = auto()
    HOMING = auto()
    STOPPED = auto()
    ERROR = auto()


class BenchCancelled(RuntimeError):
    """Eine laufende Bench-Aktion wurde kontrolliert abgebrochen."""


class BenchController:
    """Steuert genau einen ESS17-RS ohne vollständigen Roboteraufbau."""

    def __init__(
        self,
        trace_recorder: Optional[BusTraceRecorder] = None,
        connection_factory=ModbusConnection,
        motor_factory=ESS17Motor,
    ):
        self.trace = trace_recorder or BusTraceRecorder()
        self._connection_factory = connection_factory
        self._motor_factory = motor_factory
        self.conn: Optional[ModbusConnection] = None
        self.motor: Optional[ESS17Motor] = None
        self.address: Optional[int] = None
        self.joint_index: Optional[int] = None
        self.session_center_pulses: Optional[int] = None
        self.state = BenchState.DISCONNECTED
        self._action_lock = threading.Lock()
        self._cancel = threading.Event()
        self.on_state_changed: Optional[Callable[[BenchState], None]] = None

    def _set_state(self, state: BenchState) -> None:
        self.state = state
        if self.on_state_changed:
            self.on_state_changed(state)

    @staticmethod
    def _validate_address(address: int) -> int:
        if isinstance(address, bool) or not isinstance(address, int):
            raise ValueError("Modbus-Adresse muss eine ganze Zahl sein.")
        if not 1 <= address <= 247:
            raise ValueError("Modbus-Adresse muss zwischen 1 und 247 liegen.")
        return address

    @staticmethod
    def _validate_joint_index(joint_index: int) -> int:
        if isinstance(joint_index, bool) or not isinstance(joint_index, int):
            raise ValueError("Achsprofil muss eine ganze Zahl sein.")
        if not 0 <= joint_index < len(JOINT_NAMES):
            raise ValueError("Achsprofil muss zwischen J1 und J6 liegen.")
        return joint_index

    @staticmethod
    def _finite_positive(value: float, name: str, *, allow_zero=False) -> float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} muss eine Zahl sein.")
        value = float(value)
        minimum_ok = value >= 0 if allow_zero else value > 0
        if not math.isfinite(value) or not minimum_ok:
            suffix = "nicht negativ" if allow_zero else "positiv"
            raise ValueError(f"{name} muss {suffix} und endlich sein.")
        return value

    def connect(self, port: str, address: int, joint_index: int) -> dict:
        if self.state != BenchState.DISCONNECTED:
            raise RuntimeError("Bench-Controller ist bereits verbunden.")
        address = self._validate_address(address)
        joint_index = self._validate_joint_index(joint_index)
        if not isinstance(port, str) or not port.strip():
            raise ValueError("Serieller Port darf nicht leer sein.")

        conn = self._connection_factory(
            port=port.strip(), trace_recorder=self.trace)
        try:
            conn.connect()
            if not conn.ping(address):
                raise ConnectionError(
                    f"Kein ESS17-RS antwortet auf Modbus-Adresse {address}."
                )
            motor = self._motor_factory(conn, address, joint_index)
            center = motor.get_position_pulses()
        except Exception:
            conn.disconnect()
            raise

        self.conn = conn
        self.motor = motor
        self.address = address
        self.joint_index = joint_index
        self.session_center_pulses = center
        self._cancel.clear()
        self._set_state(BenchState.CONNECTED)
        self.trace.record_info(
            f"Bench-Session: Adresse {address}, Profil {JOINT_NAMES[joint_index]}, "
            f"Zentrum {center} Pulse"
        )
        return self.get_status()

    def disconnect(self) -> None:
        self._cancel.set()
        if self.motor is not None and self.motor.is_enabled:
            try:
                self.motor.stop()
            except Exception:
                pass
        if self.conn is not None:
            self.conn.disconnect()
        self.conn = None
        self.motor = None
        self.address = None
        self.joint_index = None
        self.session_center_pulses = None
        self._set_state(BenchState.DISCONNECTED)

    def scan(self, port: str, addresses: Iterable[int]) -> list[int]:
        address_list = [self._validate_address(value) for value in addresses]
        if self.conn is not None and self.conn.connected:
            return self.conn.scan_bus(address_list)
        conn = self._connection_factory(
            port=port.strip(), trace_recorder=self.trace)
        conn.connect()
        try:
            return conn.scan_bus(address_list)
        finally:
            conn.disconnect()

    def _require_motor(self) -> ESS17Motor:
        if self.motor is None or self.conn is None or not self.conn.connected:
            raise ConnectionError("Nicht mit einer Einzelachse verbunden.")
        return self.motor

    def enable(self) -> None:
        motor = self._require_motor()
        motor.enable()
        self._set_state(BenchState.ENABLED)

    def disable(self) -> None:
        self._cancel.set()
        motor = self._require_motor()
        motor.disable()
        self._set_state(BenchState.CONNECTED)

    def clear_alarm(self) -> None:
        motor = self._require_motor()
        motor.clear_alarm()
        time.sleep(0.2)
        if motor.has_alarm():
            self._set_state(BenchState.ERROR)
            raise RuntimeError("Der Motoralarm ist nach Clear Error weiterhin aktiv.")
        self._set_state(BenchState.ENABLED if motor.is_enabled else BenchState.CONNECTED)

    def stop(self, emergency: bool = False) -> None:
        self._cancel.set()
        motor = self._require_motor()
        if emergency:
            motor.emergency_stop()
        else:
            motor.stop()
        self._set_state(BenchState.STOPPED)

    def rebase_session_center(self) -> int:
        motor = self._require_motor()
        center = motor.get_position_pulses()
        self.session_center_pulses = center
        self.trace.record_info(f"Session-Zentrum neu gesetzt: {center} Pulse")
        return center

    def get_status(self) -> dict:
        motor = self._require_motor()
        status = motor.get_status()
        position = status["position_pulses"]
        status["position_motor_revs"] = position / MOTOR_POSITION_UNITS_PER_REV
        status["session_offset_motor_revs"] = (
            0.0 if self.session_center_pulses is None else
            (position - self.session_center_pulses) / MOTOR_POSITION_UNITS_PER_REV
        )
        status["state"] = self.state.name
        status["address"] = self.address
        status["joint_name"] = JOINT_NAMES[self.joint_index]
        if status.get("error_code", 0):
            self._set_state(BenchState.ERROR)
        return status

    def read_register(self, address: int) -> int:
        if isinstance(address, bool) or not isinstance(address, int):
            raise ValueError("Registeradresse muss eine ganze Zahl sein.")
        if not 0 <= address <= 0xFFFF:
            raise ValueError("Registeradresse muss zwischen 0x0000 und 0xFFFF liegen.")
        self._require_motor()
        return self.conn.read_register(self.address, address)

    def _begin_action(self) -> None:
        if not self._action_lock.acquire(blocking=False):
            raise RuntimeError("Eine Bench-Aktion läuft bereits.")
        self._cancel.clear()

    def _end_action(self) -> None:
        if self._action_lock.locked():
            self._action_lock.release()

    def _validate_motion_parameters(
        self,
        speed_rpm: int,
        accel_ms: int,
        session_limit_revs: float,
        stall_timeout_s: float,
    ) -> tuple[int, int, float, float]:
        if isinstance(speed_rpm, bool) or not isinstance(speed_rpm, int):
            raise ValueError("Motordrehzahl muss eine ganze Zahl sein.")
        if not 1 <= speed_rpm <= 60:
            raise ValueError("Bench-Drehzahl muss zwischen 1 und 60 rpm liegen.")
        if isinstance(accel_ms, bool) or not isinstance(accel_ms, int):
            raise ValueError("Rampenzeit muss eine ganze Zahl sein.")
        if not 50 <= accel_ms <= 10_000:
            raise ValueError("Rampenzeit muss zwischen 50 und 10000 ms liegen.")
        limit = self._finite_positive(
            session_limit_revs, "Session-Bewegungshülle")
        stall = self._finite_positive(stall_timeout_s, "Blockade-Zeit")
        return speed_rpm, accel_ms, limit, stall

    def _check_session_target(self, target_pulses: int, limit_revs: float) -> None:
        if self.session_center_pulses is None:
            raise RuntimeError("Session-Zentrum ist nicht gesetzt.")
        max_delta = round(limit_revs * MOTOR_POSITION_UNITS_PER_REV)
        delta = abs(target_pulses - self.session_center_pulses)
        if delta > max_delta:
            raise ValueError(
                "Ziel liegt außerhalb der Session-Bewegungshülle: "
                f"{delta / MOTOR_POSITION_UNITS_PER_REV:.3f} Motorumdrehungen "
                f"> {limit_revs:.3f}."
            )

    def _monitor_target(
        self,
        target_pulses: int,
        timeout_s: float,
        stall_timeout_s: float,
        progress: Optional[Callable[[dict], None]] = None,
    ) -> dict:
        motor = self._require_motor()
        started = time.monotonic()
        last_progress = started
        last_position = motor.get_position_pulses()
        progress_threshold = max(1, POSITION_TOLERANCE_PULSES // 2)
        while time.monotonic() - started < timeout_s:
            if self._cancel.is_set():
                raise BenchCancelled("Bench-Bewegung wurde gestoppt.")
            status = motor.get_status()
            position = status["position_pulses"]
            error = abs(target_pulses - position)
            if progress:
                progress(status)
            if status["error_code"]:
                raise RuntimeError(
                    f"Motoralarm während Fahrt: {status['error_text']}"
                )
            if error <= POSITION_TOLERANCE_PULSES and not status["is_moving"]:
                status["duration_s"] = time.monotonic() - started
                status["final_error_pulses"] = error
                return status
            if abs(position - last_position) >= progress_threshold:
                last_position = position
                last_progress = time.monotonic()
            elif (error > POSITION_TOLERANCE_PULSES and
                  time.monotonic() - last_progress >= stall_timeout_s):
                raise RuntimeError(
                    "Mögliche Blockade: Position verändert sich seit "
                    f"{stall_timeout_s:.1f} s nicht ausreichend "
                    f"(Restfehler {error} Pulse)."
                )
            time.sleep(0.1)
        raise TimeoutError(
            f"Ziel {target_pulses} wurde nicht innerhalb von {timeout_s:.1f} s erreicht."
        )

    def _execute_target(
        self,
        target_pulses: int,
        speed_rpm: int,
        accel_ms: int,
        timeout_s: float,
        stall_timeout_s: float,
        progress: Optional[Callable[[dict], None]] = None,
    ) -> dict:
        motor = self._require_motor()
        self._set_state(BenchState.MOVING)
        try:
            motor.move_to_pulses(
                target_pulses=target_pulses,
                speed_rpm=speed_rpm,
                accel_ms=accel_ms,
                decel_ms=accel_ms,
                wait=False,
            )
            result = self._monitor_target(
                target_pulses, timeout_s, stall_timeout_s, progress)
            self._set_state(BenchState.ENABLED)
            return result
        except BenchCancelled:
            try:
                motor.stop()
            finally:
                self._set_state(BenchState.STOPPED)
            raise
        except Exception:
            try:
                motor.stop()
            finally:
                self._set_state(BenchState.ERROR)
            raise

    def move_relative_motor_revs(
        self,
        delta_revs: float,
        *,
        speed_rpm: int = 5,
        accel_ms: int = DEFAULT_ACCEL_TIME_MS,
        session_limit_revs: float = 1.0,
        timeout_s: float = 30.0,
        stall_timeout_s: float = 2.0,
        progress: Optional[Callable[[dict], None]] = None,
    ) -> dict:
        motor = self._require_motor()
        delta = self._finite_positive(
            abs(delta_revs), "Relativweg") * (1 if delta_revs > 0 else -1)
        speed_rpm, accel_ms, limit, stall = self._validate_motion_parameters(
            speed_rpm, accel_ms, session_limit_revs, stall_timeout_s)
        target = motor.get_position_pulses() + round(
            delta * MOTOR_POSITION_UNITS_PER_REV)
        self._check_session_target(target, limit)
        self._begin_action()
        try:
            return self._execute_target(
                target, speed_rpm, accel_ms, timeout_s, stall, progress)
        finally:
            self._end_action()

    def move_relative_joint_degrees(
        self,
        delta_deg: float,
        *,
        speed_rpm: int = 5,
        accel_ms: int = DEFAULT_ACCEL_TIME_MS,
        session_limit_revs: float = 1.0,
        timeout_s: float = 30.0,
        stall_timeout_s: float = 2.0,
        progress: Optional[Callable[[dict], None]] = None,
    ) -> dict:
        motor = self._require_motor()
        delta = self._finite_positive(
            abs(delta_deg), "Relativweg") * (1 if delta_deg > 0 else -1)
        speed_rpm, accel_ms, limit, stall = self._validate_motion_parameters(
            speed_rpm, accel_ms, session_limit_revs, stall_timeout_s)
        current = motor.get_position_pulses()
        target = current + angle_to_pulses(self.joint_index, delta)
        target_deg = pulses_to_angle(self.joint_index, target)
        lower, upper = JOINT_LIMITS_DEG[self.joint_index]
        if not lower <= target_deg <= upper:
            raise ValueError(
                f"Ziel {target_deg:.2f}° außerhalb der Profilgrenzen "
                f"[{lower:.1f}°, {upper:.1f}°]."
            )
        self._check_session_target(target, limit)
        self._begin_action()
        try:
            return self._execute_target(
                target, speed_rpm, accel_ms, timeout_s, stall, progress)
        finally:
            self._end_action()

    def run_cycle_test(
        self,
        amplitude_revs: float,
        cycles: int,
        *,
        speed_rpm: int = 5,
        accel_ms: int = DEFAULT_ACCEL_TIME_MS,
        dwell_s: float = 0.25,
        session_limit_revs: float = 1.0,
        timeout_per_move_s: float = 30.0,
        stall_timeout_s: float = 2.0,
        progress: Optional[Callable[[int, int, dict], None]] = None,
    ) -> dict:
        motor = self._require_motor()
        amplitude = self._finite_positive(amplitude_revs, "Amplitude")
        dwell = self._finite_positive(dwell_s, "Pause", allow_zero=True)
        if isinstance(cycles, bool) or not isinstance(cycles, int) or not 1 <= cycles <= 1000:
            raise ValueError("Zykluszahl muss zwischen 1 und 1000 liegen.")
        speed_rpm, accel_ms, limit, stall = self._validate_motion_parameters(
            speed_rpm, accel_ms, session_limit_revs, stall_timeout_s)
        center = motor.get_position_pulses()
        delta = round(amplitude * MOTOR_POSITION_UNITS_PER_REV)
        targets = [center + delta, center - delta]
        for target in targets:
            self._check_session_target(target, limit)

        self._begin_action()
        started = time.monotonic()
        completed_moves = 0
        try:
            total_moves = cycles * 2 + 1
            for cycle in range(1, cycles + 1):
                for target in targets:
                    result = self._execute_target(
                        target, speed_rpm, accel_ms, timeout_per_move_s, stall)
                    completed_moves += 1
                    if progress:
                        progress(completed_moves, total_moves, result)
                    if dwell and self._cancel.wait(dwell):
                        raise BenchCancelled("Zyklustest wurde gestoppt.")
            result = self._execute_target(
                center, speed_rpm, accel_ms, timeout_per_move_s, stall)
            completed_moves += 1
            if progress:
                progress(completed_moves, total_moves, result)
            return {
                "cycles": cycles,
                "moves": completed_moves,
                "duration_s": time.monotonic() - started,
                "center_pulses": center,
            }
        finally:
            self._end_action()

    def home_test(
        self,
        *,
        confirmed: bool,
        mode: Optional[int] = None,
        speed_rpm: int = 5,
        return_speed_rpm: int = 2,
        accel_ms: int = DEFAULT_ACCEL_TIME_MS,
        timeout_s: float = 60.0,
        offset_pulses: int = 0,
    ) -> dict:
        motor = self._require_motor()
        if confirmed is not True:
            raise RuntimeError(
                "Homing-Test erfordert die ausdrückliche Bestätigung der "
                "verdrahteten und konfigurierten Origin-Eingänge."
            )
        if mode is None:
            mode = HOMING_MODES[self.joint_index]
        timeout_s = self._finite_positive(timeout_s, "Homing-Timeout")
        self._begin_action()
        initial = motor.get_position_pulses()
        motion_observed = False
        started = time.monotonic()
        self._set_state(BenchState.HOMING)
        try:
            motor.home(
                mode=mode,
                speed_rpm=speed_rpm,
                return_speed_rpm=return_speed_rpm,
                accel_ms=accel_ms,
                offset_pulses=offset_pulses,
                wait=False,
            )
            while time.monotonic() - started < timeout_s:
                if self._cancel.is_set():
                    raise BenchCancelled("Homing-Test wurde gestoppt.")
                status = motor.get_status()
                if status["error_code"]:
                    raise RuntimeError(
                        f"Motoralarm beim Homing: {status['error_text']}"
                    )
                if (status["is_moving"] or
                        abs(status["position_pulses"] - initial) >
                        POSITION_TOLERANCE_PULSES):
                    motion_observed = True
                if (motion_observed and not status["is_moving"] and
                        abs(status["position_pulses"] - offset_pulses) <=
                        POSITION_TOLERANCE_PULSES):
                    motor.is_homed = True
                    motor.target_pulses = offset_pulses
                    self.session_center_pulses = status["position_pulses"]
                    status["motion_observed"] = True
                    status["duration_s"] = time.monotonic() - started
                    self._set_state(BenchState.ENABLED)
                    return status
                time.sleep(0.2)
            detail = "keine Bewegung erkannt" if not motion_observed else (
                "Stillstand/Offset nicht bestätigt"
            )
            raise TimeoutError(
                f"Homing-Test nicht sicher bestätigt ({detail})."
            )
        except BenchCancelled:
            motor.stop()
            self._set_state(BenchState.STOPPED)
            raise
        except Exception:
            motor.stop()
            self._set_state(BenchState.ERROR)
            raise
        finally:
            self._end_action()

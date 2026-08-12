"""Hardwarefreie Tests für Einzelachsen-Bench und Buslogger."""

import csv
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent))

from bench_controller import BenchController, BenchState
from bus_trace import BusTraceRecorder
from config import MOTOR_POSITION_UNITS_PER_REV


class FakeConnection:
    def __init__(self, port=None, trace_recorder=None):
        self.port = port
        self.trace = trace_recorder
        self.connected = False
        self.registers = {0x0007: 0x1234}

    def connect(self):
        self.connected = True
        return True

    def disconnect(self):
        self.connected = False

    def ping(self, address):
        return address in (1, 3)

    def scan_bus(self, addresses):
        return [address for address in addresses if self.ping(address)]

    def read_register(self, slave_id, address):
        return self.registers.get(address, 0)


class FakeMotor:
    def __init__(self, conn, slave_id, joint_index):
        self.conn = conn
        self.slave_id = slave_id
        self.joint_index = joint_index
        self.is_enabled = False
        self.is_homed = False
        self.position = 100
        self.target_pulses = None
        self.stopped = False

    def enable(self):
        self.is_enabled = True

    def disable(self):
        self.is_enabled = False

    def stop(self):
        self.stopped = True

    def emergency_stop(self):
        self.stopped = True

    def clear_alarm(self):
        pass

    def has_alarm(self):
        return False

    def get_position_pulses(self):
        return self.position

    def move_to_pulses(self, target_pulses, **_kwargs):
        if not self.is_enabled:
            raise RuntimeError("disabled")
        self.target_pulses = target_pulses
        self.position = target_pulses

    def home(self, *, offset_pulses=0, **_kwargs):
        if not self.is_enabled:
            raise RuntimeError("disabled")
        self.position = offset_pulses

    def get_status(self):
        target_error = None
        if self.target_pulses is not None:
            target_error = self.target_pulses - self.position
        return {
            "position_pulses": self.position,
            "position_deg": self.position / 1000.0,
            "speed_rpm": 0,
            "error_code": 0,
            "error_text": "Kein Alarm",
            "motion_status": 0,
            "is_moving": False,
            "target_pulses": self.target_pulses,
            "target_error_pulses": target_error,
        }


class StalledMotor(FakeMotor):
    def move_to_pulses(self, target_pulses, **_kwargs):
        if not self.is_enabled:
            raise RuntimeError("disabled")
        self.target_pulses = target_pulses

    def get_status(self):
        status = super().get_status()
        status["speed_rpm"] = 5
        status["is_moving"] = True
        return status


@pytest.fixture
def controller():
    ctrl = BenchController(
        connection_factory=FakeConnection,
        motor_factory=FakeMotor,
    )
    ctrl.connect("FAKE", address=1, joint_index=0)
    ctrl.enable()
    return ctrl


def test_single_motor_connection_does_not_require_six_axes():
    ctrl = BenchController(
        connection_factory=FakeConnection,
        motor_factory=FakeMotor,
    )
    status = ctrl.connect("FAKE", address=3, joint_index=2)
    assert status["address"] == 3
    assert ctrl.state is BenchState.CONNECTED
    assert ctrl.scan("FAKE", range(1, 5)) == [1, 3]


def test_motor_revolution_move_and_session_envelope(controller):
    result = controller.move_relative_motor_revs(
        0.1, speed_rpm=5, session_limit_revs=0.5)
    assert result["final_error_pulses"] == 0
    assert controller.motor.position == 100 + round(
        0.1 * MOTOR_POSITION_UNITS_PER_REV)
    assert controller.state is BenchState.ENABLED

    with pytest.raises(ValueError, match="Bewegungshülle"):
        controller.move_relative_motor_revs(
            1.0, speed_rpm=5, session_limit_revs=0.5)


def test_cycle_returns_to_its_start_position(controller):
    start = controller.motor.position
    summary = controller.run_cycle_test(
        amplitude_revs=0.05,
        cycles=3,
        speed_rpm=5,
        dwell_s=0,
        session_limit_revs=0.5,
    )
    assert summary["moves"] == 7
    assert controller.motor.position == start


def test_homing_requires_confirmation_and_rebases_center(controller):
    with pytest.raises(RuntimeError, match="Bestätigung"):
        controller.home_test(confirmed=False)

    result = controller.home_test(
        confirmed=True, mode=0, speed_rpm=5, return_speed_rpm=2,
        timeout_s=1,
    )
    assert result["motion_observed"] is True
    assert controller.session_center_pulses == 0
    assert controller.motor.is_homed is True


def test_read_only_register_access(controller):
    assert controller.read_register(0x0007) == 0x1234
    with pytest.raises(ValueError):
        controller.read_register(0x10000)


def test_stall_detection_stops_and_sets_error():
    ctrl = BenchController(
        connection_factory=FakeConnection,
        motor_factory=StalledMotor,
    )
    ctrl.connect("FAKE", address=1, joint_index=0)
    ctrl.enable()
    with pytest.raises(RuntimeError, match="Blockade"):
        ctrl.move_relative_motor_revs(
            0.1, speed_rpm=5, session_limit_revs=0.5,
            stall_timeout_s=0.05, timeout_s=1,
        )
    assert ctrl.state is BenchState.ERROR
    assert ctrl.motor.stopped is True


def test_bus_trace_raw_and_csv(tmp_path):
    recorder = BusTraceRecorder(max_events=100)
    csv_path = tmp_path / "trace.csv"
    recorder.start_recording(csv_path)
    payload = bytes.fromhex("01 03 00 07 00 01 35 CB")
    assert recorder.record_raw(True, payload) == payload
    recorder.record_operation(
        "RX", "Read Holding Register", slave_id=1,
        address=0x0007, values=[0x1234],
    )
    recorder.stop_recording()

    events = recorder.snapshot()
    assert any(event.layer == "RAW" and event.payload_hex.startswith("01 03")
               for event in events)
    assert any(event.layer == "OP" and event.values == "0x1234"
               for event in events)
    with csv_path.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    assert any(row["payload_hex"].startswith("01 03") for row in rows)

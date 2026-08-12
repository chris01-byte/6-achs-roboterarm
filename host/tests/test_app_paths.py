import sys

from app_paths import (
    active_config_path,
    log_dir,
    user_config_dir,
    user_state_dir,
)
from config import _resolve_serial_port


def test_home_override_separates_config_and_state(tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOTERARM_BENCH_HOME", str(tmp_path))

    assert user_config_dir() == tmp_path / "config"
    assert user_state_dir() == tmp_path / "state"
    assert log_dir() == tmp_path / "state" / "logs"
    assert (tmp_path / "state" / "logs").is_dir()


def test_frozen_app_copies_default_config_only_once(tmp_path, monkeypatch):
    bundle = tmp_path / "bundle"
    bundle.mkdir()
    default_config = bundle / "robot_config.yaml"
    default_config.write_text("serial:\n  port: auto\n", encoding="utf-8")

    monkeypatch.setattr(sys, "frozen", True, raising=False)
    monkeypatch.setattr(sys, "_MEIPASS", str(bundle), raising=False)
    monkeypatch.setenv("ROBOTERARM_BENCH_HOME", str(tmp_path / "user"))

    copied = active_config_path()
    assert copied.read_text(encoding="utf-8") == default_config.read_text(encoding="utf-8")

    copied.write_text("custom: true\n", encoding="utf-8")
    assert active_config_path().read_text(encoding="utf-8") == "custom: true\n"


def test_platform_default_serial_ports():
    assert _resolve_serial_port("auto", platform_name="nt") == "COM3"
    assert _resolve_serial_port("auto", platform_name="posix") == "/dev/ttyUSB0"
    assert _resolve_serial_port("COM8", platform_name="nt") == "COM8"
    assert _resolve_serial_port("/dev/ttyACM0", platform_name="posix") == "/dev/ttyACM0"

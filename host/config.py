"""
Zentrale Konfiguration für den 6-Achs-Roboterarm mit ESS-RS485-Antrieben.

Lädt Hardware-Parameter aus robot_config.yaml (benutzerfreundlich editierbar)
und stellt sie als Python-Konstanten und Hilfs-Funktionen bereit.

Fallback: Wenn YAML nicht gefunden wird, werden Standardwerte verwendet.
"""

import os

import numpy as np
from typing import Dict, Any

from app_paths import active_config_path

# =============================================================================
# YAML laden
# =============================================================================
_YAML_PATH = active_config_path()


def _load_yaml() -> Dict[str, Any]:
    """Lädt die YAML-Konfiguration und lehnt ungültige Dateien sicher ab."""
    try:
        import yaml
        with open(_YAML_PATH, 'r', encoding='utf-8') as f:
            loaded = yaml.safe_load(f)
        if loaded is None:
            return {}
        if not isinstance(loaded, dict):
            raise ValueError("Die YAML-Wurzel muss eine Zuordnung sein.")
        return loaded
    except ImportError:
        print("WARNUNG: PyYAML nicht installiert – verwende Standardwerte.")
        print("         Installieren mit: pip install pyyaml")
        return {}
    except FileNotFoundError:
        print(f"WARNUNG: {_YAML_PATH} nicht gefunden – verwende Standardwerte.")
        return {}
    except (OSError, ValueError) as error:
        raise RuntimeError(f"Ungültige Roboterkonfiguration {_YAML_PATH}: {error}") from error
    except yaml.YAMLError as error:
        raise RuntimeError(f"YAML-Fehler in {_YAML_PATH}: {error}") from error


_cfg = _load_yaml()

# =============================================================================
# RS485 / Modbus RTU Verbindungsparameter
# =============================================================================
def _resolve_serial_port(configured_port=None, *, platform_name=None) -> str:
    value = "auto" if configured_port is None else str(configured_port).strip()
    if value.lower() != "auto":
        return value
    current_platform = os.name if platform_name is None else platform_name
    return "COM3" if current_platform == "nt" else "/dev/ttyUSB0"


_serial = _cfg.get("serial", {})
SERIAL_PORT = _resolve_serial_port(_serial.get("port", "auto"))
BAUDRATE = _serial.get("baudrate", 115200)
PARITY = _serial.get("parity", "N")
STOPBITS = _serial.get("stopbits", 1)
BYTESIZE = _serial.get("bytesize", 8)
MODBUS_TIMEOUT = _serial.get("timeout", 0.5)

# =============================================================================
# Gelenkkonfiguration (aus YAML joints-Liste)
# =============================================================================
_joints = _cfg.get("joints", [])
_DEFAULT_JOINTS = [
    {"name": "Basis (J1)", "address": 1, "gear_ratio": 50.0,
     "limit_neg": -150, "limit_pos": 150, "homing_mode": 0},
    {"name": "Schulter (J2)", "address": 2, "gear_ratio": 100.0,
     "limit_neg": -150, "limit_pos": 150, "homing_mode": 0},
    {"name": "Ellbogen (J3)", "address": 3, "gear_ratio": 80.0,
     "limit_neg": -150, "limit_pos": 150, "homing_mode": 0},
    {"name": "Handgelenk Rot (J4)", "address": 4, "gear_ratio": 30.0,
     "limit_neg": -150, "limit_pos": 150, "homing_mode": 0},
    {"name": "Handgelenk Kipp (J5)", "address": 5, "gear_ratio": 30.0,
     "limit_neg": -150, "limit_pos": 150, "homing_mode": 0},
    {"name": "Flansch (J6)", "address": 6, "gear_ratio": 20.0,
     "limit_neg": -150, "limit_pos": 150, "homing_mode": 0},
]

if not _joints:
    _joints = _DEFAULT_JOINTS

JOINT_NAMES = [j["name"] for j in _joints]
JOINT_ADDRESSES = [j["address"] for j in _joints]
GEAR_RATIOS = [j["gear_ratio"] for j in _joints]
HOMING_MODES = [j["homing_mode"] for j in _joints]

JOINT_LIMITS_DEG = np.array([[j["limit_neg"], j["limit_pos"]] for j in _joints])
JOINT_LIMITS_RAD = JOINT_LIMITS_DEG * np.pi / 180.0

# =============================================================================
# Motor-Parameter
# =============================================================================
_motor = _cfg.get("motor", {})
# Die Encoderauflösung (1000 PPR beim ESS17-RS04/07) ist nicht automatisch
# die Modbus-Positionseinheit. Diese wird vom Treiber festgelegt und muss beim
# Einmessen explizit als position_units_per_rev konfiguriert werden.
MOTOR_ENCODER_PPR = _motor.get("encoder_ppr", 1000)
MOTOR_POSITION_UNITS_PER_REV = _motor.get(
    "position_units_per_rev", _motor.get("steps_per_rev", 3200)
)
# Kompatibilitätsalias für bestehende Imports.
MOTOR_STEPS_PER_REV = MOTOR_POSITION_UNITS_PER_REV
JOINT_WARNING_DEG = _motor.get("warning_angle", 155.0)

# =============================================================================
# Geschwindigkeitsparameter
# =============================================================================
_speed = _cfg.get("speed", {})
DEFAULT_JOINT_SPEED_DEG_S = _speed.get("default_deg_per_sec", 30.0)
TEST_MAX_JOINT_SPEED_DEG_S = _speed.get("test_max_deg_per_sec", 10.0)
DEFAULT_ACCEL_TIME_MS = _speed.get("default_accel_ms", 500)
DEFAULT_DECEL_TIME_MS = _speed.get("default_decel_ms", 500)
MIN_ACCEL_TIME_MS = _speed.get("min_accel_ms", 100)
MAX_ACCEL_TIME_MS = _speed.get("max_accel_ms", 2000)

# Legacy-Kompatibilität
DEFAULT_SPEED_RPM = 60
TEST_MAX_SPEED_RPM = 30

# =============================================================================
# Homing-Parameter
# =============================================================================
_homing = _cfg.get("homing", {})
DEFAULT_HOMING_SPEED_RPM = _homing.get("speed_rpm", 20)
DEFAULT_HOMING_RETURN_RPM = _homing.get("return_speed_rpm", 5)
DEFAULT_HOMING_ACCEL_MS = _homing.get("accel_ms", 300)
EXTERNAL_HOMING_INPUT_CONFIRMED = _homing.get("external_input_confirmed", False)

# =============================================================================
# Sicherheit
# =============================================================================
_safety = _cfg.get("safety", {})
WATCHDOG_INTERVAL_S = _safety.get("watchdog_interval", 0.5)
COMM_TIMEOUT_MAX_RETRIES = _safety.get("comm_retries", 3)
POSITION_TOLERANCE_PULSES = _safety.get("position_tolerance_pulses", 50)
COLLISION_CHECK_ENABLED = _safety.get("collision_check", True)

# =============================================================================
# DH-Parameter
# =============================================================================
_dh = _cfg.get("dh_parameters", None)
if _dh:
    DH_PARAMS = np.array(_dh)
else:
    DH_PARAMS = np.array([
        [0, np.pi/2, 0.10, 0],
        [0.25, 0, 0, 0],
        [0.20, 0, 0, 0],
        [0, np.pi/2, 0, 0],
        [0, -np.pi/2, 0, 0],
        [0, 0, 0.08, 0],
    ])

# =============================================================================
# Kollisionsparameter
# =============================================================================
_coll = _cfg.get("collision", {})
COLLISION_SEGMENT_RADII = _coll.get("segment_radii", [0.04, 0.035, 0.03, 0.025, 0.02, 0.02])
COLLISION_SAFETY_MARGIN = _coll.get("safety_margin", 0.01)
COLLISION_MIN_HEIGHT = _coll.get("min_height", 0.02)


def _validate_configuration() -> None:
    """Prüft Werte, die für sichere sechsachsige Bewegungen zwingend sind."""
    if len(_joints) != 6:
        raise ValueError(f"Es werden genau 6 Gelenke erwartet, gefunden: {len(_joints)}")
    if len(set(JOINT_ADDRESSES)) != len(JOINT_ADDRESSES):
        raise ValueError("Modbus-Adressen müssen eindeutig sein.")
    if any(not isinstance(address, int) or not 1 <= address <= 247 for address in JOINT_ADDRESSES):
        raise ValueError("Modbus-Adressen müssen ganze Zahlen zwischen 1 und 247 sein.")
    if any(ratio <= 0 for ratio in GEAR_RATIOS):
        raise ValueError("Alle Getriebeübersetzungen müssen positiv sein.")
    if MOTOR_ENCODER_PPR <= 0 or MOTOR_POSITION_UNITS_PER_REV <= 0:
        raise ValueError("Encoder- und Positionsauflösung müssen positiv sein.")
    if len(DH_PARAMS) != 6 or DH_PARAMS.shape != (6, 4):
        raise ValueError("DH-Parameter müssen eine 6x4-Matrix sein.")
    if len(COLLISION_SEGMENT_RADII) != 6:
        raise ValueError("collision.segment_radii muss sechs Werte enthalten.")
    for index, limits in enumerate(JOINT_LIMITS_DEG):
        if limits[0] >= limits[1]:
            raise ValueError(f"Ungültige Gelenkgrenzen für Achse {index}: {limits}")


_validate_configuration()

# =============================================================================
# ESS17-RS Modbus Register-Adressen
# =============================================================================
class REG:
    """Modbus Holding Register Adressen des ESS17-RS."""
    ERROR_CODE = 0x0006
    MOTION_STATUS = 0x0007
    CURRENT_POS_HIGH = 0x000A
    CURRENT_POS_LOW = 0x000B
    CURRENT_SPEED = 0x000C
    JOG_SPEED = 0x001D
    JOG_ACCEL_TIME = 0x001E
    JOG_DECEL_TIME = 0x001F
    ACCEL_TIME = 0x0021
    DECEL_TIME = 0x0022
    POSITION_SPEED = 0x0023
    TARGET_POS_HIGH = 0x0024
    TARGET_POS_LOW = 0x0025
    CONTROL = 0x0027
    SPECIAL_CMD = 0x002D
    HOMING_MODE = 0x0031
    HOMING_SPEED = 0x0032
    HOMING_RETURN_SPD = 0x0033
    HOMING_ACCEL_TIME = 0x0034
    HOME_OFFSET_HIGH = 0x0035
    HOME_OFFSET_LOW = 0x0036
    CMD_MOTOR_RELEASE = 0x0011
    CMD_MOTOR_ENABLE = 0x0012
    CMD_ALARM_CLEAR = 0x0021
    CMD_CLEAR_POSITION = 0x0031
    CMD_SAVE_PARAMS = 0x0042


class CTRL:
    """Bit-Masken für das Steuerregister 0x0027."""
    START_POSITION = 0x0001
    START_VELOCITY = 0x0002
    RELATIVE_MODE = 0x0004
    INTERRUPT_MOVE = 0x0008
    START_HOMING = 0x0010
    STOP_NORMAL = 0x0100
    STOP_EMERGENCY = 0x0200


ALARM_CODES = {
    0x00: "Kein Alarm",
    0x01: "Err1: Überstrom / Kurzschluss",
    0x02: "Err2: Überspannung",
    0x03: "Err3: Unterspannung",
    0x05: "Err5: Positionsabweichung zu groß",
}

# =============================================================================
# Umrechnungsfunktionen
# =============================================================================

def pulses_per_degree(joint_index: int) -> float:
    """Motorpulse pro Grad Gelenkbewegung."""
    return (MOTOR_STEPS_PER_REV * GEAR_RATIOS[joint_index]) / 360.0


def angle_to_pulses(joint_index: int, angle_deg: float) -> int:
    """Grad → Motorpulse."""
    return int(round(angle_deg * pulses_per_degree(joint_index)))


def pulses_to_angle(joint_index: int, pulses: int) -> float:
    """Motorpulse → Grad."""
    return pulses / pulses_per_degree(joint_index)


def joint_deg_per_sec_to_motor_rpm(joint_index: int, deg_per_sec: float) -> int:
    """°/s am Gelenk → Motor-RPM (unter Berücksichtigung Getriebe)."""
    rpm = deg_per_sec * GEAR_RATIOS[joint_index] / 6.0
    return max(1, int(round(rpm)))


def motor_rpm_to_joint_deg_per_sec(joint_index: int, rpm: int) -> float:
    """Motor-RPM → °/s am Gelenk."""
    return rpm * 6.0 / GEAR_RATIOS[joint_index]

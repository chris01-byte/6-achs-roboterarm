"""
Unit-Tests für Roboterarm-Konfiguration, Kinematik und Kollision.

Ausführung:
    cd host
    python -m pytest tests/ -v
"""
import sys
import math
import numpy as np
from pathlib import Path

# Projektpfad hinzufügen
sys.path.insert(0, str(Path(__file__).parent.parent))

from config import (
    angle_to_pulses, pulses_to_angle,
    joint_deg_per_sec_to_motor_rpm, pulses_per_degree,
    JOINT_LIMITS_DEG, JOINT_NAMES,
)
from trajectory import calculate_proportional_accel_ms, cartesian_linear_interpolation
from collision import CollisionChecker


# =============================================================================
# config.py Tests
# =============================================================================
class TestConfig:
    def test_joint_names_count(self):
        assert len(JOINT_NAMES) == 6

    def test_joint_limits_count(self):
        assert len(JOINT_LIMITS_DEG) == 6

    def test_angle_to_pulses_zero(self):
        """0° muss 0 Pulse ergeben."""
        for i in range(6):
            assert angle_to_pulses(i, 0.0) == 0

    def test_angle_to_pulses_symmetry(self):
        """Positive und negative Winkel gleicher Betrag."""
        for i in range(6):
            pos = angle_to_pulses(i, 45.0)
            neg = angle_to_pulses(i, -45.0)
            assert pos == -neg

    def test_pulses_to_angle_roundtrip(self):
        """angle→pulses→angle muss konsistent sein."""
        for i in range(6):
            original = 30.0
            pulses = angle_to_pulses(i, original)
            back = pulses_to_angle(i, pulses)
            assert abs(back - original) < 0.1, f"Joint {i}: {back} != {original}"

    def test_pulses_per_degree_positive(self):
        for i in range(6):
            assert pulses_per_degree(i) > 0

    def test_speed_conversion_positive(self):
        for i in range(6):
            rpm = joint_deg_per_sec_to_motor_rpm(i, 30.0)
            assert rpm > 0


# =============================================================================
# trajectory.py Tests
# =============================================================================
class TestTrajectory:
    def test_proportional_accel_short_move(self):
        """Kurzer Weg → kürzere Rampe."""
        short = calculate_proportional_accel_ms(5.0, 30.0, 300, 50, 500)
        long = calculate_proportional_accel_ms(90.0, 30.0, 300, 50, 500)
        assert short <= long

    def test_proportional_accel_min_clamp(self):
        """Sehr kurzer Weg darf nicht unter Minimum fallen."""
        result = calculate_proportional_accel_ms(0.1, 30.0, 300, 50, 500)
        assert result >= 50

    def test_proportional_accel_max_clamp(self):
        """Sehr langer Weg darf nicht über Maximum gehen."""
        result = calculate_proportional_accel_ms(999.0, 30.0, 300, 50, 500)
        assert result <= 500

    def test_cartesian_linear_interpolation_endpoints(self):
        """Start und Ende müssen in Interpolation enthalten sein."""
        start = [0.0, 0.0, 0.0]
        end = [1.0, 0.0, 0.0]
        points = cartesian_linear_interpolation(start, end, steps=5)
        assert len(points) == 5
        np.testing.assert_allclose(points[0], start, atol=1e-10)
        np.testing.assert_allclose(points[-1], end, atol=1e-10)


# =============================================================================
# collision.py Tests
# =============================================================================
class TestCollision:
    def test_zero_position_safe(self):
        """Nullstellung sollte kollisionsfrei sein."""
        checker = CollisionChecker()
        safe, info = checker.check_configuration([0, 0, 0, 0, 0, 0])
        assert safe, f"Nullstellung unsicher: {info}"

    def test_clearance_positive(self):
        """Mindestabstand in Nullstellung positiv."""
        checker = CollisionChecker()
        clearance = checker.get_clearance([0, 0, 0, 0, 0, 0])
        assert clearance > 0

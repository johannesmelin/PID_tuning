from __future__ import annotations

from pathlib import Path
import sys
import unittest


PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT / "src"))

from motion_control.arm import PinchmanGeometry  # noqa: E402


class GeometryTest(unittest.TestCase):
    def test_forward_inverse_round_trip(self) -> None:
        geometry = PinchmanGeometry()
        for expected in (
            (150.0, 520.0, 0.0),
            (-200.0, 400.0, -120.0),
            (200.0, 600.0, 80.0),
        ):
            angles = geometry.inverse_kinematics(*expected)
            actual = geometry.forward_kinematics(angles)
            for actual_value, expected_value in zip(actual, expected):
                self.assertAlmostEqual(actual_value, expected_value, places=6)


if __name__ == "__main__":
    unittest.main()

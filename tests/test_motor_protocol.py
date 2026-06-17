from __future__ import annotations

from pathlib import Path
import sys
import unittest


PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT / "src"))

from motion_control.motor_protocol import (  # noqa: E402
    ACCEL_POSITION_ACCEL,
    PidBytes,
    build_read_acceleration_command,
    build_read_pid_index_command,
    build_read_pid_command,
    build_write_acceleration_command,
    build_write_pid_index_ram_command,
    build_write_pid_ram_command,
    parse_acceleration_reply,
    parse_pid_index_reply,
    parse_pid_reply,
    parse_write_pid_index_reply,
)


class ProtocolTest(unittest.TestCase):
    def test_legacy_pid_read_and_write_layout(self) -> None:
        self.assertEqual(build_read_pid_command(), bytes([0x30, 0, 0, 0, 0, 0, 0, 0]))
        pid = PidBytes(
            torque_p=1,
            torque_i=2,
            speed_p=3,
            speed_i=4,
            position_p=5,
            position_i=6,
        )
        self.assertEqual(
            build_write_pid_ram_command(pid),
            bytes([0x31, 0, 1, 2, 3, 4, 5, 6]),
        )
        self.assertEqual(
            parse_pid_reply(bytes([0x30, 0, 10, 11, 12, 13, 14, 15])),
            PidBytes(
                torque_p=10,
                torque_i=11,
                speed_p=12,
                speed_i=13,
                position_p=14,
                position_i=15,
            ),
        )

    def test_indexed_float_pid_layout(self) -> None:
        self.assertEqual(
            build_read_pid_index_command(0x07),
            bytes([0x30, 0x07, 0, 0, 0, 0, 0, 0]),
        )
        self.assertEqual(
            build_write_pid_index_ram_command(0x07, 1.0),
            bytes([0x31, 0x07, 0, 0, 0, 0, 0x80, 0x3F]),
        )
        self.assertEqual(
            parse_pid_index_reply(bytes([0x30, 0x07, 0, 0, 0, 0, 0x80, 0x3F]), 0x07),
            1.0,
        )
        self.assertEqual(
            parse_write_pid_index_reply(bytes([0x31, 0x07, 0, 0, 0, 0, 0x80, 0x3F]), 0x07),
            1.0,
        )

    def test_acceleration_read_and_write_layout(self) -> None:
        self.assertEqual(
            build_read_acceleration_command(ACCEL_POSITION_ACCEL),
            bytes([0x42, 0, 0, 0, 0, 0, 0, 0]),
        )
        self.assertEqual(
            build_write_acceleration_command(0x01, 10000),
            bytes([0x43, 1, 0, 0, 0x10, 0x27, 0, 0]),
        )
        self.assertEqual(
            parse_acceleration_reply(bytes([0x42, 1, 0, 0, 0x10, 0x27, 0, 0]), 1),
            10000,
        )


if __name__ == "__main__":
    unittest.main()

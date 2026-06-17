from __future__ import annotations

from dataclasses import dataclass
import struct


CMD_READ_PID = 0x30
CMD_WRITE_PID_RAM = 0x31
CMD_READ_ACCELERATION = 0x42
CMD_WRITE_ACCELERATION = 0x43
CMD_READ_MULTI_TURN_ANGLE = 0x92
CMD_STOP = 0x81
CMD_ABSOLUTE_POSITION = 0xA4

PID_FIELDS = (
    "torque_p",
    "torque_i",
    "speed_p",
    "speed_i",
    "position_p",
    "position_i",
)

LEGACY_PID_FIELDS = (
    "torque_p",
    "torque_i",
    "speed_p",
    "speed_i",
    "position_p",
    "position_i",
)

PID_INDEX_BY_FIELD = {
    # Motor Motion Protocol V4.2 names these "current loop" parameters.
    # The older Arduino code/UI used "torque" for the same control loop.
    "torque_p": 0x01,
    "torque_i": 0x02,
    "speed_p": 0x04,
    "speed_i": 0x05,
    "position_p": 0x07,
    "position_i": 0x08,
}

ACCEL_POSITION_ACCEL = 0x00
ACCEL_POSITION_DECEL = 0x01


@dataclass(frozen=True)
class PidBytes:
    torque_p: float
    torque_i: float
    speed_p: float
    speed_i: float
    position_p: float
    position_i: float
    mode: str = "legacy_bytes"

    def as_dict(self) -> dict[str, float | str]:
        payload: dict[str, float | str] = {name: float(getattr(self, name)) for name in PID_FIELDS}
        payload["_mode"] = self.mode
        return payload

    def legacy_values_are_all_zero(self) -> bool:
        return all(float(getattr(self, name)) == 0.0 for name in LEGACY_PID_FIELDS)


@dataclass(frozen=True)
class AccelLimits:
    position_accel_dps_s: int | None
    position_decel_dps_s: int | None

    def as_dict(self) -> dict[str, int | None]:
        return {
            "position_accel_dps_s": self.position_accel_dps_s,
            "position_decel_dps_s": self.position_decel_dps_s,
        }


def empty_command(command: int) -> bytes:
    return bytes([command, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])


def build_stop_command() -> bytes:
    return empty_command(CMD_STOP)


def build_read_multiturn_angle_command() -> bytes:
    return empty_command(CMD_READ_MULTI_TURN_ANGLE)


def build_absolute_position_command(
    angle_hundredths: int,
    max_speed_dps: int,
) -> bytes:
    data = bytearray(empty_command(CMD_ABSOLUTE_POSITION))
    data[2:4] = int(max_speed_dps).to_bytes(2, byteorder="little", signed=False)
    data[4:8] = int(angle_hundredths).to_bytes(4, byteorder="little", signed=True)
    return bytes(data)


def build_read_pid_command() -> bytes:
    # Legacy byte PID layout observed on the PinchMan motors:
    # DATA[2:8] = current P/I, speed P/I, position P/I.
    return empty_command(CMD_READ_PID)


def build_read_pid_index_command(index: int) -> bytes:
    data = bytearray(empty_command(CMD_READ_PID))
    data[1] = int(index) & 0xFF
    return bytes(data)


def build_write_pid_ram_command(pid: PidBytes) -> bytes:
    data = bytearray(empty_command(CMD_WRITE_PID_RAM))
    for offset, name in enumerate(LEGACY_PID_FIELDS, start=2):
        data[offset] = clamp_u8(getattr(pid, name))
    return bytes(data)


def build_write_pid_index_ram_command(index: int, value: float) -> bytes:
    data = bytearray(empty_command(CMD_WRITE_PID_RAM))
    data[1] = int(index) & 0xFF
    data[4:8] = struct.pack("<f", float(value))
    return bytes(data)


def build_read_acceleration_command(index: int) -> bytes:
    data = bytearray(empty_command(CMD_READ_ACCELERATION))
    data[1] = int(index) & 0xFF
    return bytes(data)


def build_write_acceleration_command(index: int, value_dps_s: int) -> bytes:
    if value_dps_s < 100 or value_dps_s > 60000:
        raise ValueError("acceleration/deceleration must be in 100..60000 dps/s")
    data = bytearray(empty_command(CMD_WRITE_ACCELERATION))
    data[1] = int(index) & 0xFF
    data[4:8] = int(value_dps_s).to_bytes(4, byteorder="little", signed=False)
    return bytes(data)


def clamp_u8(value: int) -> int:
    value = int(value)
    if value < 0 or value > 255:
        raise ValueError("PID values must be in 0..255")
    return value


def _require_eight_bytes(data: bytes | bytearray) -> bytes:
    payload = bytes(data)
    if len(payload) != 8:
        raise ValueError(f"Expected 8 data bytes, got {len(payload)}")
    return payload


def require_command(data: bytes | bytearray, expected_command: int) -> bytes:
    payload = _require_eight_bytes(data)
    if payload[0] != expected_command:
        raise ValueError(
            f"Expected reply command 0x{expected_command:02X}, "
            f"got 0x{payload[0]:02X}"
        )
    return payload


def parse_multiturn_angle_hundredths(data: bytes | bytearray) -> int:
    payload = require_command(data, CMD_READ_MULTI_TURN_ANGLE)
    return int.from_bytes(payload[4:8], "little", signed=True)


def parse_pid_reply(data: bytes | bytearray) -> PidBytes:
    payload = require_command(data, CMD_READ_PID)
    return PidBytes(
        torque_p=payload[2],
        torque_i=payload[3],
        speed_p=payload[4],
        speed_i=payload[5],
        position_p=payload[6],
        position_i=payload[7],
    )


def parse_pid_index_reply(data: bytes | bytearray, expected_index: int) -> float:
    payload = require_command(data, CMD_READ_PID)
    if payload[1] != (int(expected_index) & 0xFF):
        raise ValueError(
            f"Expected PID index 0x{expected_index:02X}, got 0x{payload[1]:02X}"
        )
    return float(struct.unpack("<f", payload[4:8])[0])


def parse_write_pid_index_reply(data: bytes | bytearray, expected_index: int) -> float:
    payload = require_command(data, CMD_WRITE_PID_RAM)
    if payload[1] != (int(expected_index) & 0xFF):
        raise ValueError(
            f"Expected PID index 0x{expected_index:02X}, got 0x{payload[1]:02X}"
        )
    return float(struct.unpack("<f", payload[4:8])[0])


def parse_acceleration_reply(data: bytes | bytearray, expected_index: int) -> int:
    payload = require_command(data, CMD_READ_ACCELERATION)
    if payload[1] != (int(expected_index) & 0xFF):
        raise ValueError(
            f"Expected acceleration index 0x{expected_index:02X}, "
            f"got 0x{payload[1]:02X}"
        )
    return int.from_bytes(payload[4:8], "little", signed=False)


def parse_write_acceleration_reply(data: bytes | bytearray, expected_index: int) -> int:
    payload = require_command(data, CMD_WRITE_ACCELERATION)
    if payload[1] != (int(expected_index) & 0xFF):
        raise ValueError(
            f"Expected acceleration index 0x{expected_index:02X}, "
            f"got 0x{payload[1]:02X}"
        )
    return int.from_bytes(payload[4:8], "little", signed=False)

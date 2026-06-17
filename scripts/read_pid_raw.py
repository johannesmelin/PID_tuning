#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
import argparse
import struct
import sys
import time
from typing import Any


PROJECT_ROOT = Path(__file__).resolve().parents[1]
SRC = PROJECT_ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from motion_control.arm import AxisConfig, CanConfig  # noqa: E402
from motion_control.motor_protocol import CMD_READ_PID, build_read_pid_index_command  # noqa: E402


PID_INDEXES = (
    (0x00, "legacy/all"),
    (0x01, "current P"),
    (0x02, "current I"),
    (0x04, "speed P"),
    (0x05, "speed I"),
    (0x07, "position P"),
    (0x08, "position I"),
)


def parse_int_auto(value: str) -> int:
    return int(value, 0)


def open_bus(args: argparse.Namespace) -> Any:
    import can

    options: dict[str, Any] = {
        "interface": args.can_backend,
        "channel": args.can_channel,
        "bitrate": args.can_bitrate,
    }
    if args.can_backend == "slcan":
        options["tty_baudrate"] = args.can_tty_baudrate
        options["sleep_after_open"] = 0.2
    return can.interface.Bus(**options)


def send_and_wait(
    bus: Any,
    motor_id: int,
    data: bytes,
    timeout_s: float,
    reply_id_offset: int,
) -> bytes | None:
    import can

    bus.send(can.Message(arbitration_id=motor_id, data=data, is_extended_id=False))
    accepted_ids = {motor_id, motor_id + reply_id_offset}
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        frame = bus.recv(max(0.0, deadline - time.time()))
        if frame is None:
            return None
        payload = bytes(frame.data)
        if frame.arbitration_id == motor_id and payload == data:
            continue
        if frame.arbitration_id not in accepted_ids:
            continue
        if len(payload) == 8 and payload[0] == CMD_READ_PID:
            return payload
    return None


def describe_payload(payload: bytes | None, expected_index: int) -> str:
    if payload is None:
        return "no reply"
    hex_payload = payload.hex(" ")
    if len(payload) != 8:
        return f"{hex_payload}  len={len(payload)}"
    raw_u32 = int.from_bytes(payload[4:8], "little", signed=False)
    raw_i32 = int.from_bytes(payload[4:8], "little", signed=True)
    raw_float = struct.unpack("<f", payload[4:8])[0]
    index_note = "" if payload[1] == expected_index else f" index_reply=0x{payload[1]:02X}"
    legacy_note = ""
    if expected_index == 0x00:
        legacy_note = (
            f" legacy_bytes=[{payload[2]}, {payload[3]}, {payload[4]}, "
            f"{payload[5]}, {payload[6]}, {payload[7]}]"
        )
    return (
        f"{hex_payload}{index_note}  "
        f"float={raw_float:.9g} u32={raw_u32} i32={raw_i32}{legacy_note}"
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Read raw PID replies from MYACTUATOR RMD motors."
    )
    parser.add_argument("--can-backend", default="slcan")
    parser.add_argument("--can-channel", default="/dev/ttyACM0")
    parser.add_argument("--can-bitrate", type=int, default=1_000_000)
    parser.add_argument("--can-tty-baudrate", type=int, default=115_200)
    parser.add_argument("--reply-id-offset", type=parse_int_auto, default=0x100)
    parser.add_argument("--timeout-s", type=float, default=0.35)
    parser.add_argument("--inner-id", type=parse_int_auto, default=0x141)
    parser.add_argument("--outer-id", type=parse_int_auto, default=0x142)
    parser.add_argument("--turn-id", type=parse_int_auto, default=0x143)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    axes = (
        AxisConfig("inner", args.inner_id, 1),
        AxisConfig("outer", args.outer_id, 1),
        AxisConfig("turn", args.turn_id, 1),
    )
    bus = open_bus(args)
    try:
        for axis in axes:
            print(f"\n{axis.name} 0x{axis.motor_id:X}")
            for index, label in PID_INDEXES:
                payload = send_and_wait(
                    bus,
                    axis.motor_id,
                    build_read_pid_index_command(index),
                    args.timeout_s,
                    args.reply_id_offset,
                )
                print(f"  0x{index:02X} {label:11s} {describe_payload(payload, index)}")
                time.sleep(0.08)
    finally:
        bus.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

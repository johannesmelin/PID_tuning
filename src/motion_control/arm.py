from __future__ import annotations

from dataclasses import asdict, dataclass, replace
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import threading
import time
from typing import Any

from .motor_protocol import (
    ACCEL_POSITION_ACCEL,
    ACCEL_POSITION_DECEL,
    CMD_ABSOLUTE_POSITION,
    CMD_READ_ACCELERATION,
    CMD_READ_MULTI_TURN_ANGLE,
    CMD_READ_PID,
    CMD_STOP,
    CMD_WRITE_ACCELERATION,
    CMD_WRITE_PID_RAM,
    PID_FIELDS,
    PID_INDEX_BY_FIELD,
    AccelLimits,
    PidBytes,
    build_absolute_position_command,
    build_read_acceleration_command,
    build_read_pid_index_command,
    build_read_multiturn_angle_command,
    build_read_pid_command,
    build_stop_command,
    build_write_acceleration_command,
    build_write_pid_index_ram_command,
    build_write_pid_ram_command,
    parse_acceleration_reply,
    parse_multiturn_angle_hundredths,
    parse_pid_index_reply,
    parse_pid_reply,
    parse_write_acceleration_reply,
    parse_write_pid_index_reply,
    require_command,
)


PARKING_POSITION = (150.0, 520.0, 0.0)


@dataclass(frozen=True)
class CanConfig:
    backend: str = "slcan"
    channel: str = "/dev/ttyACM0"
    bitrate: int = 1_000_000
    tty_baudrate: int = 115_200


@dataclass(frozen=True)
class AxisConfig:
    name: str
    motor_id: int
    direction: int


@dataclass(frozen=True)
class MotorConfig:
    gear_ratio: float = 6.0
    reply_id_offset: int = 0x100


@dataclass(frozen=True)
class JointAngles:
    inner_deg: float
    outer_deg: float
    turn_deg: float


@dataclass(frozen=True)
class MotionPlan:
    start_angles: dict[str, int]
    targets: dict[str, int]
    distances: dict[str, int]
    speeds_dps: dict[str, int]
    max_speed_dps: int

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class PinchmanGeometry:
    upper_arm_mm: float = 360.0
    lower_arm_mm: float = 360.0
    z_length_mm: float = -120.0
    min_x_mm: float = -350.0
    max_x_mm: float = 350.0
    min_position_z_mm: float = -240.0
    max_position_z_mm: float = 0.0
    extended_z_min_y_mm: float = 560.0
    max_extended_position_z_mm: float = 120.0
    min_distance_mm: float = 356.0
    max_distance_mm: float = 700.0
    max_turn_deg: float = 50.0

    def max_allowed_z_mm(self, y_mm: float) -> float:
        if y_mm > self.extended_z_min_y_mm:
            return self.max_extended_position_z_mm
        return self.max_position_z_mm

    def inverse_kinematics(self, x_mm: float, y_mm: float, z_mm: float) -> JointAngles:
        radial = math.hypot(x_mm, y_mm)
        reach = math.sqrt(x_mm * x_mm + y_mm * y_mm + z_mm * z_mm)
        max_z_mm = self.max_allowed_z_mm(y_mm)

        if x_mm <= self.min_x_mm or x_mm >= self.max_x_mm:
            raise ValueError(
                f"x {x_mm:.1f} mm is outside {self.min_x_mm:.1f}..{self.max_x_mm:.1f} mm"
            )
        if z_mm <= self.min_position_z_mm or z_mm > max_z_mm:
            raise ValueError(
                f"z {z_mm:.1f} mm is outside {self.min_position_z_mm:.1f}..{max_z_mm:.1f} mm"
            )
        if radial >= self.max_distance_mm:
            raise ValueError(
                f"radial distance {radial:.1f} mm is above max {self.max_distance_mm:.1f} mm"
            )
        if radial <= self.min_distance_mm:
            raise ValueError(
                f"radial distance {radial:.1f} mm is below min {self.min_distance_mm:.1f} mm"
            )
        if reach <= 0.0:
            raise ValueError("target is at zero reach")

        turn_raw_deg = math.degrees(math.atan2(y_mm, x_mm))
        if turn_raw_deg <= 0.0:
            turn_deg = -(90.0 + turn_raw_deg)
        else:
            turn_deg = 90.0 - abs(turn_raw_deg)

        if abs(turn_deg) >= self.max_turn_deg:
            raise ValueError(
                f"turn angle {turn_deg:.1f} deg is outside +/-{self.max_turn_deg:.1f} deg"
            )

        alpha_deg = math.degrees(math.atan2(z_mm, radial))
        cos_a = (
            self.upper_arm_mm * self.upper_arm_mm
            + reach * reach
            - self.lower_arm_mm * self.lower_arm_mm
        ) / (2.0 * self.upper_arm_mm * reach)
        cos_b = (
            self.lower_arm_mm * self.lower_arm_mm
            + reach * reach
            - self.upper_arm_mm * self.upper_arm_mm
        ) / (2.0 * self.lower_arm_mm * reach)

        angle_a_deg = math.degrees(math.acos(self._clamp_unit(cos_a)))
        angle_b_deg = math.degrees(math.acos(self._clamp_unit(cos_b)))
        return JointAngles(
            inner_deg=alpha_deg + angle_a_deg,
            outer_deg=-(angle_b_deg - alpha_deg),
            turn_deg=turn_deg,
        )

    def forward_kinematics(self, angles: JointAngles) -> tuple[float, float, float]:
        inner_rad = math.radians(angles.inner_deg)
        outer_rad = math.radians(angles.outer_deg)
        radial = (
            self.upper_arm_mm * math.cos(inner_rad)
            + self.lower_arm_mm * math.cos(outer_rad)
        )
        z_mm = (
            self.upper_arm_mm * math.sin(inner_rad)
            + self.lower_arm_mm * math.sin(outer_rad)
        )
        turn_raw_rad = math.radians(90.0 - angles.turn_deg)
        x_mm = radial * math.cos(turn_raw_rad)
        y_mm = radial * math.sin(turn_raw_rad)
        return x_mm, y_mm, z_mm

    @staticmethod
    def _clamp_unit(value: float) -> float:
        return max(-1.0, min(1.0, value))


def calculate_synchronized_speeds(
    current_angles: dict[str, int],
    targets: dict[str, int],
    max_speed_dps: int,
    arrival_tolerance_hundredths: int,
) -> MotionPlan:
    if max_speed_dps <= 0:
        raise ValueError("speed_dps must be greater than zero")

    distances = {
        name: abs(int(targets[name]) - int(current_angles[name]))
        for name in targets
    }
    max_distance = max(distances.values(), default=0)
    speeds: dict[str, int] = {}
    if max_distance <= arrival_tolerance_hundredths:
        speeds = {name: 0 for name in targets}
    else:
        for name, distance in distances.items():
            if distance <= arrival_tolerance_hundredths:
                speeds[name] = 0
            else:
                speeds[name] = max(
                    1,
                    min(max_speed_dps, int(round(max_speed_dps * distance / max_distance))),
                )
    return MotionPlan(
        start_angles=dict(current_angles),
        targets=dict(targets),
        distances=distances,
        speeds_dps=speeds,
        max_speed_dps=max_speed_dps,
    )


class RmdMotorController:
    def __init__(
        self,
        bus: Any,
        bus_lock: threading.RLock,
        axis: AxisConfig,
        motor_config: MotorConfig,
    ) -> None:
        self.bus = bus
        self.bus_lock = bus_lock
        self.axis = axis
        self.motor_config = motor_config
        self.last_command: str | None = None
        self.last_reply_hex: str | None = None
        self.last_error: str | None = None
        self.pid_mode: str | None = None

    @property
    def accepted_reply_ids(self) -> tuple[int, ...]:
        return (self.axis.motor_id, self.axis.motor_id + self.motor_config.reply_id_offset)

    def _message(self, data: bytes) -> Any:
        import can

        return can.Message(
            arbitration_id=self.axis.motor_id,
            data=data,
            is_extended_id=False,
        )

    def _send_and_wait_reply(
        self,
        data: bytes,
        expected_cmd: int | None,
        label: str,
        timeout_s: float = 0.2,
    ) -> bytes | None:
        import can

        msg = self._message(data)
        with self.bus_lock:
            self.last_command = label
            self.last_error = None
            try:
                self.bus.send(msg)
            except can.CanError as exc:
                self.last_error = f"CAN send failed: {exc}"
                return None

            deadline = time.time() + timeout_s
            while time.time() < deadline:
                frame = self.bus.recv(max(0.0, deadline - time.time()))
                if frame is None:
                    break
                if frame.arbitration_id == msg.arbitration_id and bytes(frame.data) == bytes(msg.data):
                    continue
                if frame.arbitration_id not in self.accepted_reply_ids:
                    continue
                if expected_cmd is not None and len(frame.data) == 8 and frame.data[0] != expected_cmd:
                    continue
                self.last_reply_hex = bytes(frame.data).hex(" ")
                return bytes(frame.data)

            self.last_error = f"No reply for {label}"
            return None

    def _send_with_retries(
        self,
        data: bytes,
        expected_cmd: int | None,
        label: str,
        attempts: int = 3,
        timeout_s: float = 0.3,
        pause_s: float = 0.03,
    ) -> bytes | None:
        last_error: str | None = None
        for attempt in range(1, attempts + 1):
            reply = self._send_and_wait_reply(
                data,
                expected_cmd,
                label if attempt == 1 else f"{label} retry {attempt}",
                timeout_s=timeout_s,
            )
            if reply is not None:
                return reply
            last_error = self.last_error
            time.sleep(pause_s)
        self.last_error = last_error
        return None

    def stop(self) -> None:
        self._send_and_wait_reply(build_stop_command(), CMD_STOP, "stop", timeout_s=0.2)

    def read_angle_hundredths(self) -> int | None:
        data = self._send_and_wait_reply(
            build_read_multiturn_angle_command(),
            CMD_READ_MULTI_TURN_ANGLE,
            "read angle",
            timeout_s=0.25,
        )
        if data is None:
            return None
        return parse_multiturn_angle_hundredths(data)

    def move_absolute_angle_hundredths(self, target: int, speed_dps: int) -> bool:
        data = self._send_and_wait_reply(
            build_absolute_position_command(target, speed_dps),
            CMD_ABSOLUTE_POSITION,
            f"0xA4 {target} at {speed_dps} dps",
            timeout_s=0.25,
        )
        if data is None:
            return False
        require_command(data, CMD_ABSOLUTE_POSITION)
        return True

    def read_pid(self) -> PidBytes | None:
        data = self._send_with_retries(
            build_read_pid_command(),
            CMD_READ_PID,
            "read PID",
            attempts=3,
            timeout_s=0.35,
        )
        if data is None:
            return None
        legacy_pid = parse_pid_reply(data)
        if not legacy_pid.legacy_values_are_all_zero():
            self.pid_mode = "legacy_bytes"
            return replace(legacy_pid, mode=self.pid_mode)

        indexed_pid = self._read_indexed_pid()
        if indexed_pid is not None:
            self.pid_mode = "indexed_float"
            return indexed_pid

        self.pid_mode = "legacy_bytes"
        return legacy_pid

    def _read_indexed_pid(self) -> PidBytes | None:
        values: dict[str, float] = {}
        for field in PID_FIELDS:
            index = PID_INDEX_BY_FIELD[field]
            data = self._send_with_retries(
                build_read_pid_index_command(index),
                CMD_READ_PID,
                f"read PID {field}",
                attempts=2,
                timeout_s=0.35,
            )
            if data is None:
                return None
            try:
                values[field] = parse_pid_index_reply(data, index)
            except ValueError as exc:
                self.last_error = str(exc)
                return None
            time.sleep(0.02)
        return PidBytes(mode="indexed_float", **values)

    def write_pid_ram(self, pid: PidBytes) -> bool:
        if self.pid_mode == "indexed_float":
            return self._write_indexed_pid_ram(pid)
        return self._write_legacy_pid_ram(pid)

    def _write_legacy_pid_ram(self, pid: PidBytes) -> bool:
        data = self._send_and_wait_reply(
            build_write_pid_ram_command(pid),
            CMD_WRITE_PID_RAM,
            "write PID RAM",
            timeout_s=0.25,
        )
        if data is None:
            return False
        require_command(data, CMD_WRITE_PID_RAM)
        return True

    def _write_indexed_pid_ram(self, pid: PidBytes) -> bool:
        for field in PID_FIELDS:
            value = getattr(pid, field)
            if not self._write_indexed_pid_field(field, float(value)):
                return False
            time.sleep(0.02)
        return True

    def _write_indexed_pid_field(self, field: str, value: float) -> bool:
        index = PID_INDEX_BY_FIELD[field]
        data = self._send_and_wait_reply(
            build_write_pid_index_ram_command(index, float(value)),
            CMD_WRITE_PID_RAM,
            f"write PID RAM {field}",
            timeout_s=0.25,
        )
        if data is None:
            return False
        try:
            parse_write_pid_index_reply(data, index)
        except ValueError as exc:
            self.last_error = str(exc)
            return False
        return True

    def read_acceleration(self, index: int) -> int | None:
        data = self._send_with_retries(
            build_read_acceleration_command(index),
            CMD_READ_ACCELERATION,
            f"read acceleration {index}",
            attempts=2,
            timeout_s=0.35,
        )
        if data is None:
            return None
        return parse_acceleration_reply(data, index)

    def write_acceleration(self, index: int, value_dps_s: int) -> bool:
        data = self._send_and_wait_reply(
            build_write_acceleration_command(index, value_dps_s),
            CMD_WRITE_ACCELERATION,
            f"write acceleration {index}={value_dps_s}",
            timeout_s=0.25,
        )
        if data is None:
            return False
        parse_write_acceleration_reply(data, index)
        return True


class PinchmanArm:
    def __init__(
        self,
        bus: Any,
        axes: tuple[AxisConfig, ...],
        motor_config: MotorConfig,
        geometry: PinchmanGeometry,
        zero_file: Path,
        arrival_tolerance_hundredths: int = 50,
    ) -> None:
        self.bus = bus
        self.axes = axes
        self.geometry = geometry
        self.zero_file = zero_file
        self.arrival_tolerance_hundredths = arrival_tolerance_hundredths
        self.bus_lock = threading.RLock()
        self.last_motion_plan: MotionPlan | None = None
        self.controllers = {
            axis.name: RmdMotorController(bus, self.bus_lock, axis, motor_config)
            for axis in axes
        }

    @classmethod
    def open(
        cls,
        can_config: CanConfig,
        axes: tuple[AxisConfig, ...],
        motor_config: MotorConfig,
        geometry: PinchmanGeometry,
        zero_file: Path,
    ) -> "PinchmanArm":
        import can

        options: dict[str, Any] = {
            "interface": can_config.backend,
            "channel": can_config.channel,
            "bitrate": can_config.bitrate,
        }
        if can_config.backend == "slcan":
            options["tty_baudrate"] = can_config.tty_baudrate
            options["sleep_after_open"] = 0.2
        return cls(
            bus=can.interface.Bus(**options),
            axes=axes,
            motor_config=motor_config,
            geometry=geometry,
            zero_file=zero_file,
        )

    def close(self) -> None:
        try:
            self.stop_all()
        finally:
            self.bus.shutdown()

    def stop_all(self) -> None:
        for axis in self.axes:
            self.controllers[axis.name].stop()

    def read_angles(self) -> dict[str, int]:
        angles: dict[str, int] = {}
        for axis in self.axes:
            angle = self.controllers[axis.name].read_angle_hundredths()
            if angle is None:
                raise RuntimeError(f"No 0x92 reply from {axis.name} motor 0x{axis.motor_id:X}")
            angles[axis.name] = angle
        return angles

    def read_pid_all(self) -> dict[str, PidBytes | None]:
        result: dict[str, PidBytes | None] = {}
        for axis in self.axes:
            result[axis.name] = self.controllers[axis.name].read_pid()
            time.sleep(0.02)
        return result

    def read_accel_all(self) -> dict[str, AccelLimits]:
        result: dict[str, AccelLimits] = {}
        for axis in self.axes:
            controller = self.controllers[axis.name]
            result[axis.name] = AccelLimits(
                position_accel_dps_s=controller.read_acceleration(ACCEL_POSITION_ACCEL),
                position_decel_dps_s=controller.read_acceleration(ACCEL_POSITION_DECEL),
            )
            time.sleep(0.02)
        return result

    def write_pid_ram(self, axis_name: str, pid: PidBytes) -> None:
        if not self.controllers[axis_name].write_pid_ram(pid):
            raise RuntimeError(f"No 0x31 reply from {axis_name} motor")

    def write_accel(self, axis_name: str, accel_dps_s: int, decel_dps_s: int) -> None:
        controller = self.controllers[axis_name]
        if not controller.write_acceleration(ACCEL_POSITION_ACCEL, accel_dps_s):
            raise RuntimeError(f"No 0x43 accel reply from {axis_name} motor")
        if not controller.write_acceleration(ACCEL_POSITION_DECEL, decel_dps_s):
            raise RuntimeError(f"No 0x43 decel reply from {axis_name} motor")

    def write_zero(self) -> dict[str, Any]:
        axes_data: dict[str, Any] = {}
        for axis in self.axes:
            angle = self.controllers[axis.name].read_angle_hundredths()
            if angle is None:
                raise RuntimeError(f"No 0x92 reply from {axis.name} motor 0x{axis.motor_id:X}")
            axes_data[axis.name] = {
                "motor_id": f"0x{axis.motor_id:X}",
                "direction": axis.direction,
                "zero_angle_hundredths": int(angle),
                "zero_angle_degrees": angle / 100.0,
            }
        data = {
            "version": 1,
            "created_at": datetime.now(timezone.utc).isoformat(),
            "source": "Pi-side machine zero; motor internal zero is not changed",
            "geometry": asdict(self.geometry),
            "axes": axes_data,
        }
        self.zero_file.parent.mkdir(parents=True, exist_ok=True)
        with self.zero_file.open("w", encoding="utf-8") as handle:
            json.dump(data, handle, indent=2, sort_keys=True)
            handle.write("\n")
        return data

    def load_zero(self) -> dict[str, Any]:
        if not self.zero_file.exists():
            raise FileNotFoundError(f"No zero file found: {self.zero_file}")
        with self.zero_file.open("r", encoding="utf-8") as handle:
            data = json.load(handle)
        for axis in self.axes:
            if axis.name not in data.get("axes", {}):
                raise ValueError(f"Zero file is missing axis {axis.name!r}")
        return data

    def zero_loaded(self) -> bool:
        try:
            self.load_zero()
        except Exception:
            return False
        return True

    def move_to_zero(self, speed_dps: int, wait: bool = True) -> dict[str, int]:
        zero = self.load_zero()
        targets = {
            axis.name: int(zero["axes"][axis.name]["zero_angle_hundredths"])
            for axis in self.axes
        }
        self.move_absolute_targets(targets, speed_dps)
        if wait:
            self.wait_until_arrived(targets)
        return targets

    def goto_xyz(
        self,
        x_mm: float,
        y_mm: float,
        z_mm: float,
        speed_dps: int,
        wait: bool = True,
    ) -> tuple[JointAngles, dict[str, int]]:
        angles = self.geometry.inverse_kinematics(x_mm, y_mm, z_mm)
        targets = self.joint_angles_to_targets(angles)
        self.move_absolute_targets(targets, speed_dps)
        if wait:
            self.wait_until_arrived(targets)
        return angles, targets

    def joint_angles_to_targets(self, angles: JointAngles) -> dict[str, int]:
        zero = self.load_zero()
        relative = {
            "inner": angles.inner_deg,
            "outer": angles.outer_deg,
            "turn": angles.turn_deg,
        }
        targets: dict[str, int] = {}
        for axis in self.axes:
            zero_angle = int(zero["axes"][axis.name]["zero_angle_hundredths"])
            delta = int(round(relative[axis.name] * 100.0 * axis.direction))
            targets[axis.name] = zero_angle + delta
        return targets

    def relative_angles(self, raw_angles: dict[str, int] | None = None) -> dict[str, float | None]:
        try:
            zero = self.load_zero()
        except Exception:
            return {axis.name: None for axis in self.axes}
        if raw_angles is None:
            raw_angles = self.read_angles()
        result: dict[str, float | None] = {}
        for axis in self.axes:
            zero_angle = int(zero["axes"][axis.name]["zero_angle_hundredths"])
            result[axis.name] = (raw_angles[axis.name] - zero_angle) * axis.direction / 100.0
        return result

    def current_xyz_from_angles(
        self,
        raw_angles: dict[str, int] | None = None,
    ) -> tuple[float, float, float] | None:
        relative = self.relative_angles(raw_angles)
        if any(value is None for value in relative.values()):
            return None
        return self.geometry.forward_kinematics(
            JointAngles(
                inner_deg=float(relative["inner"]),
                outer_deg=float(relative["outer"]),
                turn_deg=float(relative["turn"]),
            )
        )

    def move_absolute_targets(self, targets: dict[str, int], speed_dps: int) -> MotionPlan:
        current = self.read_angles()
        plan = calculate_synchronized_speeds(
            current,
            targets,
            max_speed_dps=speed_dps,
            arrival_tolerance_hundredths=self.arrival_tolerance_hundredths,
        )
        self.last_motion_plan = plan
        for axis in self.axes:
            axis_speed = plan.speeds_dps[axis.name]
            if axis_speed <= 0:
                continue
            ok = self.controllers[axis.name].move_absolute_angle_hundredths(
                int(targets[axis.name]),
                int(axis_speed),
            )
            if not ok:
                raise RuntimeError(f"No 0xA4 reply from {axis.name} motor 0x{axis.motor_id:X}")
            time.sleep(0.02)
        return plan

    def wait_until_arrived(
        self,
        targets: dict[str, int],
        timeout_s: float = 120.0,
        poll_s: float = 0.2,
    ) -> None:
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            angles = self.read_angles()
            errors = {name: abs(angles[name] - int(targets[name])) for name in targets}
            if all(error <= self.arrival_tolerance_hundredths for error in errors.values()):
                return
            time.sleep(poll_s)
        raise TimeoutError(f"Timed out waiting for targets: {targets}")


DEFAULT_AXES: tuple[AxisConfig, ...] = (
    AxisConfig(name="inner", motor_id=0x141, direction=-1),
    AxisConfig(name="outer", motor_id=0x142, direction=1),
    AxisConfig(name="turn", motor_id=0x143, direction=-1),
)

# Motion Control

Web interface for tuning and testing the three MYACTUATOR RMD X6-H motors in
the PinchMan arm. This project does not use a camera.

The app keeps the same motion basis as `robotic_arm`:

- machine zero is stored on the Pi with `write_zero`,
- `move_to_zero` moves back to the stored absolute encoder values,
- `go_to_parking` moves to `x=150, y=520, z=0`,
- position moves use the same inverse kinematics and `0xA4` absolute position
  command,
- the three motor speeds are scaled from movement distance so the axes arrive
  at approximately the same time,
- `Speed dps` is the maximum speed for the motor with the longest move,
  limited to `1..30 dps` by default.

## Hardware

- Raspberry Pi host.
- CANable on `/dev/ttyACM0`.
- CANable in `slcan` mode.
- CAN bitrate `1000000`.
- CANable serial baudrate `115200`.
- Inner motor: `0x141`.
- Outer motor: `0x142`.
- Turn motor: `0x143`.

The default zero file is:

```text
configs/pinchman_zero.json
```

`motion_planner` can only show the current `x,y,z` row when this file exists.
Use `write_zero` once in the web UI, or copy the known-good zero file from
`robotic_arm/configs/pinchman_zero.json` when setting up a fresh Pi/project.

## Run

The app can use the same Python environment that already works for
`robotic_arm`:

```bash
cd ~/projects/motion_control
/home/johannes/projects/oak_camera/.venv/bin/python scripts/motion_control_web.py \
  --host 0.0.0.0 \
  --port 5015 \
  --can-channel /dev/ttyACM0
```

Open:

```text
http://johannesmelin.local:5015
```

If `/dev/ttyACM0` is not writable after reconnecting the CANable:

```bash
sudo chmod a+rw /dev/ttyACM0
```

## Interface

The left side contains:

- `write_zero`
- `move_to_zero`
- `go_to_parking`
- `stop`
- `quit`
- `Speed dps`
- `motion_planner`

`motion_planner` has three coordinate rows:

1. current position, calculated from the live motor angles and the stored zero
   file,
2. next position,
3. position thereafter.

`Delay ms` is the pause between the two commanded positions. Both target rows
are checked against the same robot workspace limits used in `robotic_arm`.
The `Speed dps` field accepts `1..30`; values outside that range show a warning
and disable motion commands.

The right side shows live motor status:

- each motor angle from `0x92`, updated by the monitor loop at 10 Hz,
- relative angle from the stored machine zero,
- PID values shown in loop order `current/torque`, `speed`, `position`,
- position planning ACC and DEC values.

PID and ACC/DEC values are refreshed about once per second and can also be
refreshed with `läs parametrar`. A missed PID/ACC/DEC reply no longer clears a
previously shown value; the UI keeps the last valid value until a new value is
read.

## PID And Acceleration Commands

The Arduino PinchMan code used the legacy byte PID layout:

```text
0x30 read PID
0x31 write PID to RAM
DATA[2:8] = current P, current I, speed P, speed I, position P, position I
```

The web UI constrains PID values to `0..255`.

Some MYACTUATOR firmware/protocol combinations use the newer Motor Motion
Protocol V4.2 indexed float layout instead:

```text
0x30 read one PID value
0x31 write one PID value to RAM
DATA[1] = parameter index
DATA[4:8] = float32 value
```

The app reads the legacy byte layout first. If a motor replies with all zero PID
bytes, the app automatically retries with the indexed float layout. The motor
status row shows the detected mode as `[legacy_bytes]` or `[indexed_float]`.
Writes use the last detected mode for that motor, so read parameters once before
writing new PID values.

In the UI the PID values are deliberately displayed in protocol loop order:

```text
current/torque P, current/torque I, speed P, speed I, position P, position I
```

For the older byte layout the six payload bytes are parsed in that same order.

`0x31` writes PID values to RAM. The values should apply immediately and do not
require a motor restart, but they are not expected to survive a power cycle.

Acceleration/deceleration uses the Motor Motion Protocol V4.2 commands:

```text
0x42 read acceleration/deceleration
0x43 write acceleration/deceleration to RAM and ROM
index 0x00 = position planning ACC
index 0x01 = position planning DEC
range = 100..60000 dps/s
```

`0x43` is documented as saved after power off. It should be changed carefully
while the motor is stationary.

## Safety Notes

Use low `Speed dps` while tuning. The UI writes PID to RAM and ACC/DEC to
RAM+ROM; verify one motor at a time when changing values substantially.

## Tests

```bash
cd ~/projects/motion_control
python3 tests/test_motor_protocol.py
```

# Bello hardware Python client

Install from the repository root with Python 3.10 or newer.

```sh
python -m pip install ./components/bello-hardware-api/bindings/python/api ./components/bello-hardware-api/bindings/python/client
```

## Read hardware

```python
from bello_hardware import Robot

with Robot.connect() as robot:
    print(robot.inventory.group_names)
    frame = robot.state_frame(timeout=1.0)
    for motor in frame.motors:
        print(motor.coordinate, motor.position)
```

| Call | Result |
| --- | --- |
| `robot.inventory.hands`, `robot.hand_state("left")` | Discover hands and read position and fault samples in inventory axis order. |
| `robot.refresh_inventory()` | Fetch and cache new inventory. Existing groups and readers keep their snapshot. |
| `robot.state_frame(groups=..., imus=..., timeout=...)` | One complete frame for the selection. Pass `exclude_imus=True` to read motor and group state without waiting for IMUs. Check sample ages, round-trip time, and sample span before using it for control. |
| `robot.power().read(timeout=...)` | A snapshot per board. Use `board.is_stale(sample)` for freshness. Optional readings such as battery charge use `None`. |

The default endpoint is `http://127.0.0.1:50051`. Pass an HTTPS URL or Unix socket path such as `unix:///run/bello/hardwared.sock` to `Robot.connect()`. For mTLS, pass `tls=TlsCredentials.from_files(...)`. [Transport configuration](../../../../../docs/configuration.md#grpc)

## Subscribe to events and camera frames

Use `robot.watch_telemetry(kinds=("motor",), groups=("leg",))` to follow individual events. A health event with `dropped_events` reports a gap even with a motor-only filter. A `TelemetryReconnected` item marks a new subscription after an interruption. Use `robot.state_frame_reader(...).read()` when repeatedly polling the same snapshot selection. [Live motor example](examples/watch_states.py)

```python
with Robot.connect() as robot:
    for camera in robot.cameras().cameras:
        print(camera.name, camera.width, camera.height)
    with robot.watch_frames("stereo", mode="latest") as frames:
        frame = next(frames)
        print(frame.sequence, frame.capture_ns, len(frame.jpeg))
```

Use `mode="ordered"` for recording. A slow recording subscriber gets an error if it misses frames. When a camera disconnects, rediscover it before starting another subscription. Exiting the context closes the stream.

## Control a motor group

Replace `leg` with a configured group. Each command supplies one target per coordinate.

```python
from bello_hardware import CoordinateTarget, Robot

with Robot.connect() as robot:
    group = robot.group("leg")
    targets = {name: CoordinateTarget.damping(kd=1.0) for name in group.coordinates}
    with group.control("example") as control:
        control.start(targets)
        control.send(targets)
```

Use `group.commandable_joints` to discover anatomical joint names. In a joint
session, every command supplies a reference for each joint and a gain pair
for each motor, keyed by its inventory name. The motor firmware applies the
gains at the shaft.

```python
from bello_hardware import JointTarget, MotorGains, Robot

with Robot.connect() as robot:
    group = robot.group("leg")
    targets = {joint: JointTarget(0.0) for joint in group.commandable_joints}
    gains = {motor.name: MotorGains(kp=0.0, kd=1.0) for motor in group.motors}
    with group.control("example", joint=True) as control:
        control.start(targets, motor_gains=gains)
        control.send(targets, motor_gains=gains)
```

| Operation | Behavior |
| --- | --- |
| `control.set_hand_positions("left", bytes([64] * 6), valid_for=0.2)` | Send a one-shot O6 target on the running arm session. Validity is in seconds. |
| `control.send(targets)` | Wait for capacity and daemon acknowledgement. |
| `control.try_submit(targets)` | Return a receipt or raise `CommandQueueFullError`. Call `receipt.result()` to wait. Default capacity is one. |
| `control.stop()` / `control.resume(targets)` | Hold damping or resume with fresh targets. Repeated stops keep the group damped. |
| `control.disable()` | Disable the motors directly and keep the lease. |
| Exit the control context | Stop, disable, and release. Use `control.close(preserve_damping=True)` to release with damping. |

A rejection closes the command stream. Resume after confirmed damping. Check group state before recovery after an ambiguous result. [Control and safety](../../../../../docs/control-and-safety.md)

[Record state frames](examples/log_hardware.py) · [View a recording](examples/view_hardware_log.py) · [Hardware client guide](../../../../../docs/api.md) · [Development](../../../../../docs/development.md)

## Motor maintenance

Use `robot.maintenance` to prepare, inspect, commit, or cancel a motor configuration operation. Keep its ID to check the outcome after reconnecting. [Motor maintenance](../../../../../docs/operations.md#re-zero-a-motor-or-update-its-firmware)

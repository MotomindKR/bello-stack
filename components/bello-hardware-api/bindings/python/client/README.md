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
    for group in frame.groups:
        for motor in group.motors:
            print(group.group, motor.coordinate, motor.position)
```

| Call | Result |
| --- | --- |
| `robot.inventory.hands`, `robot.hand_state("left")` | Discover hands and read position and fault samples in inventory axis order. |
| `robot.refresh_inventory()` | Fetch and cache new inventory. Existing group handles keep their layout. |
| `robot.state_frame(groups=..., imus=..., timeout=...)` | Wait for a complete frame. Omit `groups` or pass an empty sequence to read all groups. Pass `imus=None` for all IMUs or `imus=()` to skip IMUs. |
| `robot.read_power(boards=..., timeout=...)` | A snapshot per board, sorted by name. Omit `boards` to read every board. Use `board.is_stale(sample)` for freshness. Each `sample.reading` is the protobuf message that `sample.kind` names. Check optional fields such as battery charge with `HasField`. |

The default endpoint is `http://127.0.0.1:50051`. An endpoint must start with `http://`, `https://`, or `unix:///absolute/path`, such as `unix:///run/bello/hardwared.sock`. `Robot.connect()` raises `ValueError` for a bare `host:port`. For mTLS, pass `tls=TlsCredentials.from_files(...)`. [Transport configuration](../../../../../docs/configuration.md#grpc)

## Subscribe to events and camera frames

Use `robot.watch_telemetry(kinds=("motor",), groups=("leg",))` to follow individual events. For motor and command-policy events, read the resolved names from `event.group` and `event.motor_name`. Reconnection fetches fresh inventory before resolving IDs again. A health event with `dropped_events` reports a gap even with a motor-only filter. A `TelemetryReconnected` item marks a new subscription after an interruption. [Live motor example](examples/watch_states.py)

Use `robot.watch_latest_state()` for the latest value of each device. It takes the same `reconnect_delay` option as `watch_telemetry`. Pass `reconnect_delay=None` to raise on a disconnect instead of resubscribing. Replace `hip` with a configured coordinate.

```python
from bello_hardware import Robot, StateUnavailableError

with Robot.connect() as robot, robot.watch_latest_state() as states:
    while (state := states.changed(timeout=1.0)) is not None:
        try:
            hip = state.coordinate("hip")
        except StateUnavailableError:
            continue
        print(state.generation, hip.monotonic_ns, hip.payload.position)
```

`states.changed()` applies the next event and returns the `RobotState`. It returns `None` when the stream ends. With `timeout`, it raises `TimeoutError` if no event arrives in time. The next call returns the pending event. `states.latest` returns the same `RobotState` without reading the stream. Look up a value with `motor`, `coordinate`, `group`, `imu`, or `health`. Each value is the latest `TelemetryEvent` for that device. The view can be partial. Until a device reports, its lookup raises `StateUnavailableError` and `health` returns `None`. A reconnect clears every value and increments `state.generation`.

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
from time import sleep

from bello_hardware import CoordinateTarget, Robot

with Robot.connect() as robot:
    group = robot.group("leg")
    period = 1.0 / group.control_rate_hz
    targets = [CoordinateTarget(kd=1.0) for _ in group.motors]
    with group.acquire_control("example") as control:
        try:
            control.enable()
            control.start(targets)
            for _ in range(10):
                sleep(period)
                control.submit(targets).result()
        finally:
            control.disable()
```

Targets follow `group.coordinates` in configured order. Each `CoordinateTarget` has `position` in radians, `velocity` in rad/s, `torque_feedforward` in N·m, and gains `kp` and `kd`. All five fields default to zero.

`robot.group()` selects the only group on a single-group robot. Record `group.layout_fingerprint` with a trained policy and pass it to `group.acquire_control(owner, expected_layout=fingerprint)` to reject a changed action layout before enabling the drives.

Use `robot.state_frame(groups=(group,), imus=()).groups[0].motors` for observations in the same slot order. The snapshot validates the group's pinned layout. Check sample ages, round-trip time, and sample span before using a frame for control.

| Operation | Behavior |
| --- | --- |
| `group.acquire_control(owner)` | Acquire and automatically renew a control lease. |
| `control.enable()` | Enable the drives with damping. |
| `control.start(targets)` | Start control from damping with fresh initial targets. |
| `control.set_hand_positions("left", bytes([64] * 6), valid_for=0.2)` | Send a one-shot O6 target on the running arm session. Validity is in seconds. |
| `control.submit(targets)` | Queue a command on a running session or raise `CommandQueueFullError`. Default capacity is one. |
| `receipt.result()` | Wait for the daemon's acknowledgement of the queued command. |
| `control.damp()` | Apply damping and keep the lease. |
| `control.disable()` | Disable the drives and keep the lease. |
| `control.release()` | Release the lease. The daemon applies damping if the group is running. |
| `control.recover()` | Recover a faulted group to Idle. |

Exiting a control or robot context releases each active lease. Call `control.disable()` before exiting if you want the drives disabled. A failed start attempts to return the group to damping. A rejected command closes the command stream. Check `control.session_state` for the client's view of the session. After confirmed damping, call `control.start(targets)` with fresh targets. After an ambiguous result, read the group state before attempting recovery. [Control and safety](../../../../../docs/control-and-safety.md)

[Record state frames](examples/log_hardware.py) · [View a recording](examples/view_hardware_log.py) · [Hardware client guide](../../../../../docs/api.md) · [Development](../../../../../docs/development.md)

## Motor maintenance

Use `robot.maintenance` to prepare, inspect, commit, or cancel a motor configuration operation. Keep its ID to check the outcome after reconnecting. [Motor maintenance](../../../../../docs/operations.md#re-zero-a-motor-or-update-its-firmware)

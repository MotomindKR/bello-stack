# Bello hardware Rust client

## Read hardware

```rust
use bello_hardware_client::{Robot, StateFrameOptions};

#[tokio::main]
async fn main() -> Result<(), bello_hardware_client::Error> {
    let robot = Robot::connect("http://127.0.0.1:50051").await?;
    let frame = robot.state_frame(StateFrameOptions::default()).await?;
    for group in frame.groups {
        for motor in group.motors {
            println!("{}: {} rad", motor.coordinate, motor.position);
        }
    }
    Ok(())
}
```

- Use `error.rpc_code()` to inspect a server failure. A missing hand gives `Some(RpcCode::NotFound)`. A daemon without the hand method gives `Some(RpcCode::Unimplemented)`.
- Set `ConnectOptions::connect_timeout` for connection setup including initial inventory. Set `ConnectOptions::read_timeout` for inventory, camera catalog, and hand-state reads. Both default to five seconds.
- Connection loads inventory. Use `robot.refresh_inventory().await?` on a mutable handle to pick up changes. Existing group handles and readers keep their snapshot.
- `robot.hands()` lists configured hands. `robot.hand_state("left").await?` reads position and fault samples in inventory axis order.
- `robot.read_power(PowerReadOptions::default()).await?` returns one snapshot per configured power board, sorted by name. Set `boards` to read only the named boards. An unknown name returns `Error::InvalidArgument`. If a board does not report within `timeout`, which defaults to five seconds, the read fails with `RpcCode::DeadlineExceeded`. For a continuous feed, subscribe to `TelemetryKind::PowerBoard` events.
- `StateFrameOptions` sets a deadline for a complete snapshot. Leave `groups` empty to read all groups, or pass handles from `robot.group(...)`. For `imus`, use `None` for all IMUs, `Some(vec![])` to omit them, or `Some(names)` to select by name. Frames and telemetry events share `MotorSnapshot`, `ImuSnapshot` and `GroupSnapshot`. Each has `monotonic_ns`, the daemon time of the frame or event, and motor and IMU snapshots add `sample_age`, the sample's age at that time. Check sample ages and span when freshness matters.
- Endpoints accept `http://`, `https://`, or `unix:///absolute/path`. For mTLS, pass `ConnectOptions::tls` a `TlsOptions` with a CA and client identity. [Transport configuration](../../../../../docs/configuration.md#grpc)

## Subscribe to events and camera frames

```rust
use bello_hardware_client::{TelemetryEvent, TelemetryKind, TelemetryOptions};

let mut events = robot.watch_telemetry(TelemetryOptions {
    kinds: vec![TelemetryKind::Motor],
    ..Default::default()
}).await?;
while let Some(event) = events.next().await? {
    if let TelemetryEvent::Motor(motor) = event {
        println!("{}: {} rad", motor.coordinate, motor.position);
    }
}
```

A health event with `dropped_events` reports subscriber lag even with a motor-only filter. `TelemetryOptions::reconnect` sets the delay before another attempt after a temporary outage, during the first subscription or an active stream. It defaults to 200 ms. Set it to `None` to return the outage as an error instead. The SDK refreshes inventory before every subscription and uses its fingerprint to bind incoming motor and group IDs to their names. `events.robot()` returns the inventory of the current subscription. The next successful subscription yields `TelemetryEvent::Reconnected` before its first payload. Use `robot.watch_latest_state(Some(Duration::from_millis(200)))` and `changed()` for the latest known values. It takes the same reconnect delay. The view can be partial, and its generation changes when a reconnect clears the cache.

```rust
use bello_hardware_client::FrameMode;
use tokio_stream::StreamExt;

let catalog = robot.cameras().await?;
for camera in catalog.cameras {
    println!("{}: {} × {}", camera.name, camera.width, camera.height);
}
let mut frames = robot.watch_frames("stereo", FrameMode::Latest).await?;
if let Some(frame) = frames.next().await.transpose()? {
    println!("frame {}: {} JPEG bytes", frame.sequence, frame.jpeg.len());
}
```

Use `FrameMode::Ordered` for recording. A slow recording subscriber gets an error if it misses frames. Drop the stream to cancel it. Rediscover the camera after a source restart before subscribing again.

## Control a motor group

Use `robot.group(None)` when inventory has exactly one group or `robot.group(Some("arms"))` to select by name. Command targets and each group's motor samples follow `group.motors()` order. Build targets with `CoordinateTarget` fields in SI units. Omitted fields filled by `Default::default()` are zero.

```rust
use bello_hardware_client::{CoordinateTarget, Robot};

#[tokio::main]
async fn main() -> Result<(), bello_hardware_client::Error> {
    let robot = Robot::connect("http://127.0.0.1:50051").await?;
    let group = robot.group(None)?;
    let frame = group.frame(group.motors().iter().map(|_| CoordinateTarget {
        kd: 1.0,
        ..Default::default()
    }))?;

    let mut control = group.acquire_control("example").await?;
    control.enable().await?;
    control.start(frame).await?;
    control.disable().await?;
    control.release().await
}
```

| Operation | Behavior |
| --- | --- |
| `group.acquire_control("example").await?` | Acquire the group lease and start automatic renewal. The session is `Ready`. |
| `enable().await?` | Enter or confirm damping, then mark the session `Damped`. |
| `start(frame).await?` | Start from `Damped`. The daemon applies the initial frame atomically with start. |
| `set_hand_positions("left", [64; 6], Duration::from_millis(200)).await?` | Send a one-shot O6 target on the running arm session. |
| `submit(frame)?` | Queue a frame while running and return a receipt. If the queue is full, the call returns `Error::QueueFull`. Default capacity is one. |
| `receipt.await?` | Wait for the daemon's acknowledgement. |
| `damp().await?` | Leave the group damped and keep the lease. |
| `disable().await?` | Disable the motors, return to `Ready`, and keep the lease. |
| `recover().await?` | Recover a faulted group and return to `Ready`. |
| `release().await?` | Release the lease. The daemon damps a running group and preserves Idle, Damped, or Fault. |

Each lease, lifecycle, and `set_hand_positions` RPC has a five-second deadline. Set `ControlOptions::rpc_timeout` to change it. The command stream has no deadline.

Dropping a session that you did not release stops renewal, closes the command stream, and releases the lease in the background on the current Tokio runtime. The daemon then damps a running group. A dropped session cannot report a failed release, and a runtime that shuts down first cancels the release. Await `release()` when you need the result. Outside a Tokio runtime, a dropped session keeps its lease until the lease expires.

For observations in target order, pass `groups: vec![group.clone()]` to `robot.state_frame(options)` and read `frame.groups[0].motors`. To pin a trained policy to its layout, save `group.layout_fingerprint()` during setup and pass the saved value to `ControlOptions::expected_layout` before acquiring control. The SDK binds each command stream to that layout and lease.

A rejection closes the command stream. If the start RPC fails or the command stream becomes uncertain during start, the SDK attempts to return the group to damping. Check `session_state()` for the current session state. After confirmed damping, call `start` with a fresh initial frame. Check group state before recovery after an ambiguous result. [Control and safety](../../../../../docs/control-and-safety.md) · [Hardware client guide](../../../../../docs/api.md)

## Motor maintenance

Use `robot.maintenance()` to prepare, inspect, commit, or cancel a motor configuration operation. Each maintenance call has a five-second deadline. Set `ConnectOptions::maintenance_timeout` to change it. If a commit times out, query the saved operation ID to learn its outcome. [Motor maintenance](../../../../../docs/operations.md#re-zero-a-motor-or-update-its-firmware)

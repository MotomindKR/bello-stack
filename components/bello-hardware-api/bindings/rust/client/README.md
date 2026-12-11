# Bello hardware Rust client

## Read hardware

```rust
use bello_hardware_client::{Robot, StateFrameOptions};

#[tokio::main]
async fn main() -> Result<(), bello_hardware_client::Error> {
    let robot = Robot::connect("http://127.0.0.1:50051").await?;
    let frame = robot.state_frame(StateFrameOptions::default()).await?;
    for motor in frame.motors {
        println!("{}: {} rad", motor.coordinate, motor.position);
    }
    Ok(())
}
```

- Use `error.rpc_code()` to inspect a server failure. A missing hand gives `Some(RpcCode::NotFound)`. A daemon without the hand method gives `Some(RpcCode::Unimplemented)`.
- Set `ConnectOptions::connect_timeout` for connection setup including initial inventory. Set `ConnectOptions::read_timeout` for inventory, camera catalog, and hand-state reads. Both default to five seconds.
- Connection loads inventory. Use `robot.refresh_inventory().await?` on a mutable handle to pick up changes. Existing group handles and readers keep their snapshot.
- `robot.hands()` lists configured hands. `robot.hand_state("left").await?` reads position and fault samples in inventory axis order.
- `StateFrameOptions` selects motor groups and IMUs and sets a deadline for a complete snapshot. Set `exclude_imus: true` for a motor and group snapshot that can complete before an IMU reports. Check sample ages and span when freshness matters.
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

A health event with `dropped_events` reports subscriber lag even with a motor-only filter. With reconnect enabled, a temporary outage during the first subscription or an active stream triggers another attempt. The SDK refreshes inventory before every subscription and uses its fingerprint to bind incoming motor and group IDs to their names. The next successful subscription yields `TelemetryEvent::Reconnected` before its first payload. Use `robot.watch_state(Default::default())` and `changed()` for the accumulated latest values. Its generation changes when a reconnect clears the cache.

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

Use `single_group()` when inventory has exactly one group, or choose a group by name at setup. Each command and group state frame follows `group.motors()` order.

```rust
use bello_hardware_client::{CoordinateTarget, Robot};

#[tokio::main]
async fn main() -> Result<(), bello_hardware_client::Error> {
    let robot = Robot::connect("http://127.0.0.1:50051").await?;
    let group = robot.single_group()?;
    let frame = group.frame(group.motors().iter().map(|_| CoordinateTarget::damping(1.0)))?;

    let mut control = group.control("example").await?;
    control.start(frame.clone()).await?;
    control.send(frame).await?;
    control.shutdown().await
}
```

| Operation | Behavior |
| --- | --- |
| `set_hand_positions("left", [64; 6], Duration::from_millis(200)).await?` | Send a one-shot O6 target on the running arm session. |
| `send(frame).await?` | Wait for capacity and daemon acknowledgement. |
| `try_submit(frame)?` | Return an awaitable receipt or `Error::QueueFull`. Default capacity is one. |
| `stop().await?` / `resume(frame).await?` | Hold damping or resume with fresh targets. Repeated stops keep the group damped. |
| `disable().await?` | Disable the motors directly and keep the lease. |
| `shutdown().await?` / `release().await?` | Shut down to disable and release. Use release alone to leave a running group damped. |

Use `group.state_frame(timeout).await?.motors` for observations in target order. To pin a trained policy to its layout, save `group.layout_fingerprint()` during setup and pass the saved value to `ControlOptions::expected_layout` before acquiring control. The SDK binds each command stream to that layout and lease.

A rejection closes the command stream. Resume after confirmed damping. Check group state before recovery after an ambiguous result. [Control and safety](../../../../../docs/control-and-safety.md) · [Hardware client guide](../../../../../docs/api.md)

## Motor maintenance

Use `robot.maintenance()` to prepare, inspect, commit, or cancel a motor configuration operation. Each maintenance call has a five-second deadline. Set `ConnectOptions::maintenance_timeout` to change it. If a commit times out, query the saved operation ID to learn its outcome. [Motor maintenance](../../../../../docs/operations.md#re-zero-a-motor-or-update-its-firmware)

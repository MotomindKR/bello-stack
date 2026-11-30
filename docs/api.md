# Hardware gRPC API

Managed SDKs · [Rust](../components/bello-hardware-api/bindings/rust/client/README.md) · [Python](../components/bello-hardware-api/bindings/python/client/README.md) · [Wire contract](../components/bello-hardware-api/proto/bello/hardware/v1/hardware.proto).

The [hardware bindings](../components/bello-hardware-api/bindings) are grouped by language. Each language has an `api/` package for generated gRPC types and a `client/` package for the managed SDK. Both use the same wire contract.

## Managed clients

| Operation | Rust | Python |
| --- | --- | --- |
| Complete motor, group, and IMU snapshot | `robot.state_frame(options).await?` | `robot.state_frame(groups=..., imus=..., timeout=...)` |
| Individual telemetry events | `robot.watch_telemetry(options).await?` | `robot.watch_telemetry(kinds=..., groups=...)` |
| Online camera catalog | `robot.cameras().await?` | `robot.cameras()` |
| JPEG frames | `robot.watch_frames(name, FrameMode::Ordered).await?` | `robot.watch_frames(name, mode="ordered")` |
| Hand feedback | `robot.hand_state(name).await?` | `robot.hand_state(name)` |
| Hand position target | `control.set_hand_positions(name, positions, validity).await?` | `control.set_hand_positions(name, positions, valid_for=...)` |
| Motor maintenance | `robot.maintenance()` | `robot.maintenance` |

A state frame holds the latest cached sample from each selected source. Use its sample ages and span to judge freshness. Telemetry delivers individual motor, group, IMU, health, command-policy, and power-board events. Use a running parent arm control session for hand writes. The SDK reuses its group lease.

## Direct clients

**Rust** · `bello-hardware-api` crate, inside an async function

```rust
use bello_hardware_api::{ListHardwareRequest, hardware_service_client::HardwareServiceClient};

let mut client = HardwareServiceClient::connect("http://127.0.0.1:50051").await?;
let inventory = client.list_hardware(ListHardwareRequest {}).await?.into_inner();
```

**Python** · Install from the repository root with `python -m pip install ./components/bello-hardware-api/bindings/python/api`.

```python
import grpc
from bello_hardware_api import hardware_pb2, hardware_pb2_grpc

with grpc.insecure_channel("127.0.0.1:50051") as channel:
    client = hardware_pb2_grpc.HardwareServiceStub(channel)
    inventory = client.ListHardware(hardware_pb2.ListHardwareRequest(), timeout=5)
```

## Hands

Call `GetHandState` and `SetHandPositions` on `bello.hardware.v1.HardwareService`.
Upgrade the daemon and clients together. Direct gRPC callers using the former
`HandService` must regenerate their bindings and switch to the hardware stub.
Managed Rust and Python callers can keep using `hand_state` and `set_hand_positions`.

## Cameras

Use the same `HardwareService` client for inventory, camera discovery, and frame subscriptions. When upgrading from `CameraSourceService`, regenerate your bindings and call `GetCameras` and `WatchFrames` on the hardware stub. The camera request and response types still live in `bello.camera.v1`.

`GetCameras` lists online streams and their encoded dimensions. With no cameras configured it returns an empty list. `WatchFrames` returns JPEGs with source sequence numbers and monotonic capture and receive timestamps. Simulated frames also include simulation time. Set `latest_only` for a preview. Ordered subscriptions end with `RESOURCE_EXHAUSTED` when the reader falls behind.

On the camera host, GStreamer can read the same JPEGs with `unixfdsrc` using the socket in `GetCameras.local_sources`. After capture restarts, call `GetCameras` again and open a new subscription or socket. Discovery lists online sources. It returns `UNAVAILABLE` while all configured sources are offline. Subscribing to a disconnected camera returns `UNAVAILABLE`. Other capture sources and motor control continue during reconnection.

## Read hardware

These calls require no lease.

| RPC | Result |
| --- | --- |
| `ListHardware` | Current inventory and device status. |
| `GetStateFrame` | Latest cached samples for the selected motors, groups, and IMUs. Returns `FAILED_PRECONDITION` until every selected source has reported. Check sample ages and span before using a frame for control. |
| `WatchTelemetry` | Stream of individual events. A `grpc_telemetry` health event reports how many events a slow subscriber lost. |

## Normal control workflow

1. **Own the group.** Call `AcquireLease` for one motor group. Renew with `RenewLease` before expiry, including while lifecycle calls are pending.
2. **Start.** `EnableGroup` enters `Damped`. `StartControl` enters `Running` with one initial target per motor.
3. **Send.** Each `StreamCommands` batch carries the group, lease token, increasing sequence, and one target per motor. Match replies by group and sequence. An accepted reply confirms daemon admission. Use telemetry for motor feedback. Domain rejections arrive in the reply. Malformed requests can terminate the stream.
4. **Finish.** `StopControl` returns to `Damped`. Resume with a fresh `StartControl`, or call `DisableGroup` and `ReleaseLease`. Lease loss while running applies damping.

[Fault recovery and state transitions](control-and-safety.md#motor-group-fsm) · [TLS and Unix sockets](configuration.md#grpc) · [Re-zeroing and firmware updates](operations.md#re-zero-a-motor-or-update-its-firmware) · [Pose service](../components/bello-pose-api/proto/bello/pose/v1/pose.proto)

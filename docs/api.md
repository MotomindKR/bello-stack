# Hardware client guide

Connect with the Rust or Python SDK to read hardware, control a group, or maintain a motor. [Rust setup and examples](../components/bello-hardware-api/bindings/rust/client/README.md) · [Python setup and examples](../components/bello-hardware-api/bindings/python/client/README.md)

## Managed clients

| Operation | Rust | Python |
| --- | --- | --- |
| Complete motor, group, and IMU snapshot | `robot.state_frame(options).await?` | `robot.state_frame(groups=..., imus=..., timeout=...)` |
| Individual telemetry events | `robot.watch_telemetry(options).await?` | `robot.watch_telemetry(kinds=..., groups=...)` |
| Latest value per device | `robot.watch_latest_state(reconnect).await?` | `robot.watch_latest_state(reconnect_delay=...)` |
| Power board snapshot | `robot.read_power(options).await?` | `robot.read_power(boards=..., timeout=...)` |
| Online camera catalog | `robot.cameras().await?` | `robot.cameras()` |
| JPEG frames | `robot.watch_frames(name, FrameMode::Ordered).await?` | `robot.watch_frames(name, mode="ordered")` |
| Hand feedback | `robot.hand_state(name).await?` | `robot.hand_state(name)` |
| Hand position target | `control.set_hand_positions(name, positions, validity).await?` | `control.set_hand_positions(name, positions, valid_for=...)` |
| Motor maintenance | `robot.maintenance()` | `robot.maintenance` |

## Read hardware

Reading hardware requires no lease. On connection, the SDK caches inventory. Use `refresh_inventory` to update device status or firmware versions. Each group's motor list in `ListHardware` defines its slot order. The group's layout fingerprint covers its name and each ordered motor and coordinate name. An application trained or calibrated for a specific order can pin that fingerprint. Motor and group IDs are local to the discovered inventory.

Read a complete snapshot with `robot.state_frame`. By default it includes all configured groups and IMUs. To read just the group you control, pass its handle in `groups` and an empty IMU selection. In Python this is `robot.state_frame(groups=(group,), imus=())`. In Rust, set `groups: vec![group.clone()]` and `imus: Some(vec![])` in `StateFrameOptions`.

Each selected device must have reported before the read can complete. Check the sample ages and span to judge freshness. Within a group, `frame.groups[i].motors` follows the same slot order as commands. Each read sends the SDK's cached inventory fingerprint. If the daemon's inventory has changed, the read fails at once with ABORTED. Call `refresh_inventory` and read again.

`robot.watch_latest_state` accumulates the latest telemetry values as they arrive. Its first update can contain only one device. A reconnect clears the values and increments the state's generation.

For a logger, subscribe to individual telemetry events. A health event with `dropped_events` reports subscriber loss, including when filtering for motor events. Motor and group events carry inventory-local IDs. The SDK binds the subscription to its discovered inventory, resolves each ID locally and refreshes the inventory on reconnect. If the daemon's inventory changes while the SDK subscribes, the subscription fails with ABORTED. A reconnect marker identifies a gap between subscriptions.

## Hands

Discover the configured hands and their axis order with `robot.hands()` in Rust or `robot.inventory.hands` in Python. Use `hand_state` for measured positions and faults. Hand feedback is available separately from state frames and telemetry. Send position targets through the running parent arm’s control session.

## Cameras

Use `cameras()` for the online catalog. An empty catalog means no cameras are configured. If every configured source is offline, discovery reports an availability error.

Use latest mode for a preview and ordered mode for recording. Frames contain JPEG bytes, source sequence numbers, and monotonic capture and receive timestamps. Simulated frames also include simulation time. An ordered stream reports an error if the subscriber falls behind. After a source restart, rediscover the camera and open a new stream. On the camera host, the catalog’s `local_sources` also gives GStreamer access to the JPEGs. [Stereo preview](../components/bello-sim/README.md#dual-milly-stereo)

## Normal control workflow

1. `group.acquire_control(owner)` acquires a lease. The SDK renews it until release. Each lease and lifecycle call has a five-second deadline. Change it with `rpc_timeout`.
2. `control.enable()` puts the drives in damping. `control.start(initial)` starts tracking one target per coordinate. The daemon installs the initial targets and enters `Running` atomically.
3. `control.submit(targets)` queues one update and returns a receipt. A full queue reports an error immediately. To wait for acceptance, call `receipt.result()` in Python or `receipt.await?` in Rust. Read feedback to observe motion.
4. `control.damp()` pauses tracking with the drives enabled. Call `start` with fresh targets to resume. `control.disable()` puts the drives in `Idle`. Both operations retain the lease.
5. `control.release()` gives up ownership. A Python control context releases on exit. Dropping a Rust session releases in the background when a Tokio runtime is running. To leave the drives disabled, call `disable()` before release. If a running group loses its lease, the daemon applies damping. An idle group stays idle and a latched fault stays latched.

[Fault recovery and state transitions](control-and-safety.md#motor-group-fsm) · [TLS and Unix sockets](configuration.md#grpc) · [Re-zeroing and firmware updates](operations.md#re-zero-a-motor-or-update-its-firmware)

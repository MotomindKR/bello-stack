# Hardware client guide

Connect with the Rust or Python SDK to read hardware, control a group, or maintain a motor. Ordered control and observations use the `bello.hardware.v2` gRPC service. Upgrade the daemon, SDKs, estimator and raw clients together. [Rust setup and examples](../components/bello-hardware-api/bindings/rust/client/README.md) · [Python setup and examples](../components/bello-hardware-api/bindings/python/client/README.md)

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

## Read hardware

Reading hardware requires no lease. On connection, the SDK caches inventory. Use `refresh_inventory` to update device status or firmware versions. Each group's motor list in `ListHardware` defines its slot order. The group's layout fingerprint covers its name and each ordered motor and coordinate name. An application trained or calibrated for a specific order can pin that fingerprint. Motor and group IDs are local to the discovered inventory.

For a control loop, read a state frame. Each selected motor, group and IMU must have reported at least once. By default the snapshot includes all groups and IMUs. Select named devices to narrow it. For motor and group data only, pass `exclude_imus=True` in Python or set `StateFrameOptions { exclude_imus: true, ..Default::default() }` in Rust. Check the sample ages and span to judge freshness.

Each group in a raw snapshot carries its layout fingerprint and motor samples in command order. Managed clients verify that layout before exposing samples. A Python controller can read the same slots it commands with `group.state_frame_reader().read().motors`. In Rust, use `group.state_frame(timeout).await?.motors`.

For repeated snapshots in Python, create a `robot.state_frame_reader(...)` and call `read()` for each frame. In Rust, `robot.watch_state(options)` accumulates the latest values as telemetry arrives. Its first update can contain only one device.

For a logger, subscribe to individual telemetry events. A health event with `dropped_events` reports subscriber loss, including when filtering for motor events. Motor and group events carry inventory-local IDs. The SDK binds the subscription to its discovered inventory, resolves each ID locally and refreshes the inventory on reconnect. A reconnect marker identifies a gap between subscriptions.

## Hands

Discover the configured hands and their axis order with `robot.hands()` in Rust or `robot.inventory.hands` in Python. Use `hand_state` for measured positions and faults. Hand feedback is available separately from state frames and telemetry. Send position targets through the running parent arm’s control session.

## Cameras

Use `cameras()` for the online catalog. An empty catalog means no cameras are configured. If every configured source is offline, discovery reports an availability error.

Use latest mode for a preview and ordered mode for recording. Frames contain JPEG bytes, source sequence numbers, and monotonic capture and receive timestamps. Simulated frames also include simulation time. An ordered stream reports an error if the subscriber falls behind. After a source restart, rediscover the camera and open a new stream. On the camera host, the catalog’s `local_sources` also gives GStreamer access to the JPEGs. [Stereo preview](../components/bello-sim/README.md#dual-milly-stereo)

## Normal control workflow

1. Open a control session with `group.control`. The SDK acquires and renews the group lease.
2. Call `start` with one target per coordinate in the discovered order. The SDK binds the command stream to the group, lease and layout once. Subsequent `send` calls carry ordered targets, sequence and validity. Acknowledgement confirms the daemon accepted the command. Use feedback to observe motion.
3. Call `stop` to enter damping and `resume` with fresh targets to run again.
4. Call `shutdown().await` in Rust or exit the Python control context to disable the group and release the lease.

[Fault recovery and state transitions](control-and-safety.md#motor-group-fsm) · [TLS and Unix sockets](configuration.md#grpc) · [Re-zeroing and firmware updates](operations.md#re-zero-a-motor-or-update-its-firmware)

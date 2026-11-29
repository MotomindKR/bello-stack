# Bello verification journeys

Run from the repository root with `nix develop --command .agents/skills/verify-bello/verify <journey>`.

| Feature | Journey | Observable result |
| --- | --- | --- |
| [Motor control](control.md) | `control` | Stale feedback faults the group. Recovery permits control again. Command timeout and lease expiry damp it. |
| [COG overcurrent](overcurrent.md) | `overcurrent` | The running group damps, takeover is blocked during the warning, and the old lease stays revoked. |
| [Motor maintenance](maintenance.md) | `maintenance` | The API reports the zeroed position and new firmware version after commit. |
| [Cameras](cameras.md) | `stereo`, `reconnect` | A rendered Milly JPEG decodes. A disconnected input can return during active motor control. |

The [development guide](../../../../docs/development.md) covers the broader workspace suite and Linux-only SocketCAN checks.

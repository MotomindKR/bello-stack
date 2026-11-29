# COG overcurrent

## Sub-features

Motor-rail warning, damping, lease revocation and control after the warning clears.

## How to get to it (user POV)

Watch group telemetry over gRPC while commanding a group. A power-board warning can take control away from the client.

## Driving it with verify-bello

Run `nix develop --command .agents/skills/verify-bello/verify overcurrent`. The fixture sends a COG motor-rail warning over a pseudo-terminal. The client observes the group change from running to damped. Lease acquisition returns unavailable until the board clears the warning. Another client can then acquire control, while renewal of the original lease is denied.

## Gotchas

This journey injects the board's warning bit. Measuring the current threshold requires a separate board test.

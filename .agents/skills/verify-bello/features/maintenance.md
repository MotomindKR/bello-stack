# Motor maintenance

## Sub-features

Bus reservation, prepare, cancel, commit, zero readback and firmware readback.

## How to get to it (user POV)

Use the motor configuration gRPC service to prepare a zero or firmware update. Inspect the operation, then cancel or commit it and poll for the outcome.

## Driving it with verify-bello

Run `nix develop --command .agents/skills/verify-bello/verify maintenance`. A peer group's active lease blocks preparation. After release, cancel keeps the original position, a committed zero reads back near zero and the emulator reports the new firmware version. The test reconnects its client and repeats commit against the same operation ID.

## Gotchas

The fixture keeps zero and firmware state in an emulator. Use this journey for the API and bus-ownership behavior.

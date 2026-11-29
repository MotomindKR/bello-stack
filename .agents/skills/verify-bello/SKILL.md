---
name: verify-bello
description: Drive Bello hardwared over gRPC with simulated devices to verify motor control, power warnings, motor maintenance, or camera streaming after a change.
---

## Launch

From the repository root, run the selected journey in the Nix development shell. For example:

```sh
nix develop --command .agents/skills/verify-bello/verify control
```

Each run launches hardwared and its own motor emulator or MuJoCo process. The motor fixture waits for its two named motors to report online. The stereo journey waits until hardwared advertises the camera. The tests create temporary deployments, local sockets and loopback CAN endpoints. They require no credentials or physical robot.

## Doctor

If inspecting a simulation you launched manually, use its own loopback address to ask hardwared which devices are available:

```sh
grpcurl -plaintext -import-path components/bello-hardware-api/proto \
  -proto bello/hardware/v1/hardware.proto -d '{}' "$BELLO_VERIFY_ADDR" \
  bello.hardware.v1.HardwareService/ListHardware
```

Set `BELLO_VERIFY_ADDR` to the host and port in that instance's deployment. Check the returned motor names and online status against the fixture. For an automated run, the test performs its own readiness check. For the configured Milly camera, GetCameras returns UNAVAILABLE until capture starts.

## Drive

Choose a journey from the [feature map](features/README.md). Run the executable `verify` with its listed argument. The Linux Nix shell supplies the full renderer and GStreamer environment. The loopback motor journeys also run on macOS. On macOS the stereo journey additionally needs the matching native MuJoCo library and loader path as described in the [simulator README](../../../components/bello-sim/README.md).

## Evidence

The helper prints the path to a unique `bello-verify-*/run.log` under `/tmp`. It records the revision, working tree status, command, and test output and checks that the named test actually passed. Report the observed state or frame alongside the path. A configuration check alone only proves that the deployment loads. Emulated CAN and serial results cover the daemon and clients. Physical drives and USB cameras need a hardware run for device-specific claims.

## Cleanup

The test owns its child processes and removes their temporary configuration and sockets on return. Its transcript survives teardown. Copy the log to persistent storage before the host clears temporary files if you need long-term evidence.

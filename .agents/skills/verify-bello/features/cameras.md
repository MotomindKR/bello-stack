# Camera streaming

## Sub-features

Discovery, rendered stereo frames, local JPEG delivery and independent input reconnection.

## How to get to it (user POV)

Connect to hardwared, call `GetCameras`, then subscribe with `WatchFrames` using the returned camera name. Local consumers can open the advertised GStreamer socket.

## Driving it with verify-bello

- Run `nix develop --command .agents/skills/verify-bello/verify stereo`. The simulator and hardwared use a private copy of the shipped Milly deployment. The client discovers `stereo` and decodes its JPEG into 3200 × 1200 pixels. The transcript includes the frame sequence, dimensions and byte count.
- Run `nix develop --command .agents/skills/verify-bello/verify reconnect`. This drives two independent test inputs during a motor lease, disconnects one, and compares its recovered frame over gRPC and the local socket. The second stream and lease stay usable.

## Gotchas

Both journeys require the GStreamer unixfd plugin. Only the stereo journey launches MuJoCo. Neither journey exercises a physical V4L2 camera.

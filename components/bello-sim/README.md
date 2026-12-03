# bello-sim

The native simulator runs headless MuJoCo physics for hardware-in-the-loop testing. Run the following
commands from the `bello-stack` root in the Linux Nix shell. If building outside
Nix, set `MUJOCO_DYNAMIC_LINK_DIR` and the loader path to the matching MuJoCo library.

## Validate and run a model

```sh
cargo run -p bello-sim -- check --config components/bello-sim/config/bello_mini.yaml
cargo run -p bello-sim -- run --config components/bello-sim/config/emulator_mini.yaml
```

The shipped profiles use [loopback UDP for CAN](../../docs/operations.md#simulate-can-without-socketcan).
On Linux and macOS, start MuJoCo first. It creates the PTYs and publishes the
slave paths at `/tmp/bello-sim/imu` and `/tmp/bello-sim/power`. Start hardwared
under the same user. For concurrent simulations, choose distinct `pty_link`
paths in MuJoCo and matching `serial_ports` in hardwared. Use `device` in
MuJoCo to open an externally provisioned port.

Each shipped model profile names its hardwared `deployment`. Both processes read the robot description path, CAN transports and simulated camera sockets from that file. Map the CAN buses used by the enabled motor groups. Disabled motors remain passive in the physics model. To switch to a local deployment, pass its path to `bello-sim run --deployment PATH` and `bello-hardwared --config PATH`. For Linux vCAN, set the deployment bus transport to `{type: socketcan, interface: vcan0}`. Use `check --export-physics PATH`
to inspect the compiled MJCF. Loading a URDF directly with `Simulation::load`
skips actuator transmissions. For the fixed-base Mini Torso, pair the [emulator](config/emulator_mini_torso.yaml)
with the [hardwared simulation profile](../bello-hardwared/config/bello-mini-torso-sim.yaml).

To model a carried mass, add a `payloads` entry with `frame`, `mass_kg`, and
`radius_m` to the model profile. The frame must have no existing inertia. Its
radius sets the mass distribution without adding collision geometry.

Press Enter to release the torso guide, and again to reset the pose and disarm
all motors. Use `--duration-seconds N` for a bounded run.

### Supported HIL startup

Set `startup_hold_until_commanded: true` to hold the starting pose while the
controller connects. Physics resumes once every enabled motor is in impedance
mode, enabled, and has received a command. A missing command leaves the
fixture held. Stopping or disabling motors after release does not reapply it.

The process integration test uses UDP and pseudo-terminals. On Linux it also checks video output with software Mesa and ffmpeg.

```sh
cargo test -p bello-sim --test simulation
```

## Linkage models

Set `physics.linkages.dual_cranks` and `physics.linkages.grippers` independently to
`explicit_rods` or `pin_to_pin`. Both default to `explicit_rods`. The ankle
setting applies to robot descriptions that declare `bello:dual_crank`. The gripper
setting applies to descriptions that declare `bello:slider_crank`.

The pin-to-pin model replaces each articulated rod with a distance constraint.
It retains ankle rod inertia on the shin at CAD neutral and gripper rod inertia
on the crank at the assembled neutral pose. This preserves robot mass and
neutral center of mass. Rigid attachment changes the effective inertia during
motion, so use explicit rods as the dynamics reference.

Dual-crank motor shafts and slider-crank gripper drives default to a provisional
armature of 0.02 kg·m² at the output shaft. Override a drive by name in
`physics.joint_dynamics`. The [Mini ankle comparison profile](config/bello_mini_ankles_comparison.yaml)
runs the fixed-shin fixture at the configured Mini ankle home.

```sh
cargo run -p bello-sim -- check --config components/bello-sim/config/bello_mini_ankles_comparison.yaml
```

### Full-robot qualification

Run the full-robot comparison from the repository root in the development shell:

```sh
cargo build --locked -p bello-sim
uv run components/bello-sim/tests/linkages/qualify.py \
  --sim "${CARGO_TARGET_DIR:-target}/debug/bello-sim" \
  --output-dir outputs/linkages
```

The comparison uses 0.02 kg·m² on each ankle crank and the gripper drive. The floating-base Mini carries its full mass. A pelvis guide assists single support, takeoff and landing. The Milly closes around a 30 mm, 20 g block, holds it under gravity while rotating its wrist, and releases it. The block contact parameters are provisional. The command prints angle and torque differences, closure residuals, gripper slip, and per-jaw forces. To include an existing Mini differential export in the workload set, pass its XML with `--baseline-mini`.

The output directory also contains MuJoCo 3.12.0 binary models and their corresponding control, wrench and native pose traces. Copy the pairs to the target CUDA host. Run at the intended training batch size, for example:

```sh
uv run components/bello-sim/tests/linkages/warp_replay.py \
  --batch 1024 outputs/linkages/*.npz
```

The Warp replay times repeated synchronized runs after compilation, checks contact and constraint capacity, and reports deviation from the native replay. Compare the same robot, batch, device and settings across modes before selecting a training profile.

## Milly physics

The [Milly emulator](config/emulator_milly.yaml) runs without serial devices.
Pair it with [hardwared's simulation profile](../bello-hardwared/config/milly-sim.yaml).
Gravity acts on the arm while motors are disabled.

```sh
cargo run -p bello-sim -- check --config components/bello-sim/config/milly.yaml
cargo run -p bello-sim -- run --config components/bello-sim/config/emulator_milly.yaml
```

## Live camera streams

Bind a camera to a `mujoco` socket in the hardwared deployment to start rendering it. Cameras bound to the same socket share one renderer. Set `offscreen_samples` in the emulator profile to adjust antialiasing.

To render an extra view on a shared socket, use the name of a deployed camera as the key. For example, with `left_gripper` bound in the deployment, `additional_camera_streams: {left_gripper: [birds_eye]}` adds the bird’s-eye view to that renderer. Hardwared publishes only the names in its own deployment.
Measure the mounting transforms and intrinsics before using the images for calibrated work.
The robot’s `hardware.yaml` supplies the mount, layout, FPS, and calibration file for each stream.
The configured width and height apply to each eye. The simulator applies each lens’s optional
fisheye calibration, packs stereo left-to-right, then uses GStreamer to encode one JPEG.
`robot.cameras()` reports the encoded dimensions, layout and host-local GStreamer socket.
`robot.watch_frames` delivers the same JPEG with its capture timestamp and sequence number.
For a physical Milly, bind the same camera name to its Linux video device in the deployment. [Camera configuration](../../docs/configuration.md#cameras)

A camera failure interrupts the stream while physics continues.

Preview Milly’s deployment-selected streams with `camera_preview preview --config components/bello-sim/config/emulator_milly_7dof_gimbal.yaml`. For a standalone preview, select a model and an independent camera profile as shown below. Both modes run without CAN devices. Native installations need GStreamer 1.28.9 or later with the base, good, and bad plugins.

```sh
cargo run -p bello-sim --example camera_preview -- preview \
  --model-config components/bello-sim/config/bello_mini_torso.yaml \
  --camera-config components/bello-sim/config/cameras_mini_torso.yaml
```

## Software video

Keep `video: null` to disable recording. In a local runtime profile, replace it
with an explicit recording configuration, for example:

```yaml
video:
  output: outputs/emulator.mp4
  width: 640
  height: 480
  fps: 30
  max_seconds: 300
  render_timeout_seconds: 600
  camera:
    body: pelvis_link
    distance_m: 3.0
    azimuth_degrees: 135
    elevation_degrees: -14
    lookat_offset_m: [0, 0, 0]
```

Poses are sampled only while the torso guide is released (or absent). Resetting
the guide pauses sampling. The explicit duration bounds retained pose memory,
which must fit within 64 MiB; reaching the bound fails the run instead of growing
memory indefinitely. The frame rate cannot exceed the simulation rate.

After the run, Linux software rendering requires Mesa EGL with llvmpipe and
ffmpeg. Ctrl-C or SIGTERM cancels rendering and encoding.

The MP4 is published only after successful encoding and never overwrites a file.
`outputs/emulator.recording/` retains the compiled visual model, video settings,
and poses. Re-render with the same executable (change the output path in
`video.json` if its previous video exists):

```bash
cargo run --locked -p bello-sim -- \
  render --recording outputs/emulator.recording

cargo test --locked -p bello-sim \
  --test video -- --ignored
```

## Dual Milly stereo

Start the dual 7-DOF fixture and its stereo camera with the following commands in separate terminals. The simulator holds the initial pose until the motors receive commands.

```sh
cargo run -p bello-sim -- run --config components/bello-sim/config/emulator_milly_7dof_gimbal.yaml
cargo run -p bello-hardwared -- --config components/bello-hardwared/config/milly-7dof-gimbal-sim.yaml
```

The hardware daemon at `127.0.0.1:50051` publishes one `stereo` stream. Each 3200 × 1200 JPEG contains the left and right 1600 × 1200 exposures from one simulation snapshot.

Both SDKs support camera frames up to 32 MiB. GStreamer and the SDKs receive the same encoded JPEG.

With the [Python SDK installed](../bello-hardware-api/bindings/python/client/README.md), discover the stereo socket on the camera host and pass it to GStreamer. Run this again after the publisher restarts.

```sh
CAMERA_SOCKET=$(python - <<'PYTHON'
from bello_hardware import Robot

with Robot.connect() as robot:
    print(robot.cameras().local_sources["stereo"].unixfd_socket)
PYTHON
)
gst-launch-1.0 unixfdsrc socket-path="$CAMERA_SOCKET" ! jpegdec ! videoconvert ! autovideosink
```

The camera profile uses measured per-eye intrinsics, OpenCV fisheye coefficients and the inverse stereo extrinsics to place the right sensor relative to the left. The left optical centre is anchored half the measured baseline from the CAD midpoint. The ELP calibration comes from `bello-vr-telepresence/config/stereo.json` at revision `bded0439` (SHA-256 `f86832f946c464d0300e0463b04a67cd0b0d6687cde2fc89569c94b585059ab3`). [ELP calibration](../../descriptions/stereo-gimbal/calibration/elp-stereo.yaml)

To configure another camera, declare its mount and layout in the hardware inventory. In its calibration file, set the per-eye dimensions and specify each optical pose as XYZ in metres followed by a WXYZ quaternion. Supply fx, fy, cx and cy in sensor pixels. Omit the four fisheye coefficients for pinhole projection. The model profile holds provisional auxiliary inertias for the gimbal and gripper linkages. [Simulation model](config/milly_7dof_gimbal.yaml)

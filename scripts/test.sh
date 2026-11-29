#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

usage() {
  cat <<'HELP'
Usage: scripts/test.sh [all | workspace | can | desktop | firmware | control | overcurrent | maintenance | stereo | reconnect]...
  all        All test suites for this host (default)
  workspace  Rust, simulator, protobuf, Python and package checks (Linux/macOS Nix shell)
  can        Linux SocketCAN and hand tests on disposable interfaces (requires sudo)
  desktop    Native portable tests, release build and package smoke test
  firmware   Compare bundled firmware with the latest upstream GitHub release (online)
  control, overcurrent, maintenance, stereo, reconnect   Run a single gRPC scenario
HELP
}
case "${1:-}" in -h|--help) usage; exit 0 ;; esac

case "$(uname -s)" in
  Linux) host=linux ;;
  Darwin) host=macos ;;
  MINGW*|MSYS*|CYGWIN*) host=windows ;;
  *) echo "Unsupported host: $(uname -s)" >&2; exit 2 ;;
esac

# Keep proof outside both the checkout and the Nix shell's temporary directory.
proof=$(mktemp -d /tmp/bello-test.XXXXXX)
scratch=$(mktemp -d "$proof/work.XXXXXX")
trap 'rm -rf -- "$scratch"' EXIT
log=$proof/run.log
echo "Evidence: $log"
run() {
  { printf '+ '; printf '%q ' "$@"; printf '\n'; } | tee -a "$log"
  "$@" 2>&1 | tee -a "$log"
}
run git rev-parse HEAD
run git status --short

if [[ $host == macos && -n ${MUJOCO_DYNAMIC_LINK_DIR:-} ]]; then
  export DYLD_LIBRARY_PATH="$MUJOCO_DYNAMIC_LINK_DIR${DYLD_LIBRARY_PATH:+:$DYLD_LIBRARY_PATH}"
fi

journey() {
  local name
  local args=(test --locked -p bello-hardware-e2e)
  local flags=(--exact --nocapture)
  case "$1" in
    control) name=control_fault_and_recovery ;;
    overcurrent) name=power_warning::cog_overcurrent_damps_running_motors_and_revokes_control ;;
    maintenance) name=configuration::re_zero_and_update_with_another_group_on_the_bus ;;
    stereo|reconnect)
      args+=(--features camera-tests)
      flags+=(--ignored)
      if [[ $1 == stereo ]]; then
        run cargo build --locked -p bello-sim
        name=milly_camera::rendered_stereo_frame
      else
        name=power_warning::camera_reconnect_preserves_motor_lease_and_overcurrent_response
      fi ;;
  esac
  run cargo "${args[@]}" --test sim_can "$name" -- "${flags[@]}" | tee "$scratch/result"
  grep -q '^test result: ok\. 1 passed; 0 failed;' "$scratch/result" || {
    echo "Cargo did not run $name" >&2; return 1
  }
}

workspace() {
  run cargo fmt --all --check
  run cargo clippy --workspace --locked --all-targets --all-features -- -D warnings
  run cargo test --workspace --locked --all-features
  journey stereo
  journey reconnect

  for profile in milly_7dof_gimbal milly_7dof_o6_gimbal; do
    run cargo run --locked -p bello-sim -- check --config "components/bello-sim/config/$profile.yaml"
  done
  run cargo test --locked -p bello-sim --lib rendered_markers_match_calibrated_pixels_through_pitch_yaw_and_roll -- --ignored
  run cargo build --locked -p bello-sim --example camera_preview
  run python3 components/bello-sim/tests/camera_preview.py "${CARGO_TARGET_DIR:-target}/debug/examples/camera_preview"
  if [[ $host == linux ]]; then
    run cargo test --locked -p bello-sim --test video -- --ignored
  fi

  run buf format --diff --exit-code
  run buf lint
  local bindings=components/bello-hardware-api/bindings/python
  run python3 "$bindings/api/scripts/generate_proto.py" --check
  (cd "$bindings/client"
   run ruff format --check .
   run ruff check .
   run mypy src/bello_hardware tests
   run pytest)
  run uv run --isolated --no-project --with numpy --with scipy --with trimesh python -m unittest discover -s scripts
  run cmp components/bello-hand/LICENSE LICENSE
  run python3 scripts/test-python-packages.py "$scratch"
}

can() (
  [[ $host == linux ]] || { echo 'SocketCAN requires Linux' >&2; exit 2; }
  run cargo run --locked -p bello-hardwared -- --check --config components/bello-hardwared/config/milly-7dof-o6-gimbal.yaml
  run sudo modprobe vcan
  run sudo modprobe vxcan
  # Delete only an interface created by this invocation. A name collision fails at add.
  export BELLO_E2E_CAN_INTERFACE="bello$$"
  run sudo ip link add dev "$BELLO_E2E_CAN_INTERFACE" type vcan
  trap 'sudo ip link del dev "$BELLO_E2E_CAN_INTERFACE"' EXIT
  run sudo ip link set dev "$BELLO_E2E_CAN_INTERFACE" up
  run cargo e2e-vcan
  run cargo test --locked -p bello-hardwared --lib vcan_confirms_own_writes_and_delivers_peer_frames -- --ignored
  run sudo env PATH=/usr/sbin:/usr/bin:/sbin:/bin bash components/bello-hand/tests/run-socketcan.sh "$(command -v python3)"
)

desktop() {
  local packages=(-p bello-hardwared -p bello-hardware-client -p bello-hardware-api
    -p bello-pose-api -p bello-robot-description -p cog-protocol -p robstride-protocol
    -p bello-sim-can -p robstride-emulator)
  local arch platform output
  output=$(mktemp -d "$scratch/desktop.XXXXXX")
  case "$(uname -m)" in arm64|aarch64) arch=arm64 ;; *) arch=$(uname -m) ;; esac
  platform=$host-$arch
  run cargo clippy --locked "${packages[@]}" --all-targets -- -D warnings
  run cargo test --locked "${packages[@]}" --all-targets
  run cargo build --locked --release
  run python scripts/package-desktop.py --platform "$platform" --output-dir "$output"
  if [[ -n ${BELLO_DESKTOP_OUTPUT:-} ]]; then
    mkdir -p "$BELLO_DESKTOP_OUTPUT"
    run cp "$output/bello-desktop-$platform.zip" "$BELLO_DESKTOP_OUTPUT/"
  fi
}

if [[ $# == 0 ]]; then set -- all; fi
for suite in "$@"; do
  case "$suite" in
    all)
      if [[ $host != windows ]]; then workspace; fi
      if [[ $host == linux ]]; then can; fi
      desktop ;;
    workspace) workspace ;;
    can) can ;;
    desktop) desktop ;;
    control|overcurrent|maintenance|stereo|reconnect) journey "$suite" ;;
    firmware) gh api repos/RobStride/Product_Information/releases/latest | run python3 scripts/check-motor-firmware.py ;;
    *) usage >&2; exit 2 ;;
  esac
done

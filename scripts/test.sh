#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

# Simulator fixtures use fixed loopback ports per test. Two copies of the same test can collide on one host.
usage() {
  cat <<'HELP'
Usage: scripts/test.sh [workspace | can | desktop]...
  With no arguments, run every suite supported on this host.
  workspace  Rust, simulator, protobuf, Python and package checks (Linux/macOS Nix shell)
  can        Linux SocketCAN and hand tests on disposable interfaces (requires sudo)
  desktop    Native portable tests, release build and package smoke test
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

workspace() {
  run cargo fmt --all --check
  run cargo clippy --workspace --locked --all-targets --all-features -- -D warnings
  run cargo build --locked -p bello-sim
  run cargo test --workspace --locked --all-features
  run uv run components/bello-sim/tests/linkages/qualify.py --sim "${CARGO_TARGET_DIR:-target}/debug/bello-sim" --output-dir "$scratch/linkages"

  for profile in milly_7dof_gimbal milly_7dof_o6_gimbal; do
    run cargo run --locked -p bello-sim -- check --config "components/bello-sim/config/$profile.yaml"
  done
  run cargo test --locked -p bello-sim --lib rendered_markers_match_calibrated_pixels_through_pitch_yaw_and_roll -- --ignored
  run cargo build --locked -p bello-sim --example camera_preview
  run python3 components/bello-sim/tests/camera_preview.py "${CARGO_TARGET_DIR:-target}/debug/examples/camera_preview"
  if [[ $host == linux ]]; then
    for profile in bello-mini bello-mini-vcan; do
      run cargo run --locked -p bello-hardwared -- --check --config "components/bello-hardwared/config/$profile.yaml"
    done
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
  run python3 scripts/test-python-packages.py "$scratch"
}

can() (
  run cargo run --locked -p bello-hardwared -- --check --config components/bello-hardwared/config/milly-7dof-o6-gimbal.yaml
  run sudo modprobe vcan
  run sudo modprobe vxcan
  # Delete only an interface created by this invocation. A name collision fails at add.
  export BELLO_E2E_CAN_INTERFACE="bello$$"
  run sudo ip link add dev "$BELLO_E2E_CAN_INTERFACE" type vcan
  trap 'sudo ip link del dev "$BELLO_E2E_CAN_INTERFACE"' EXIT
  run sudo ip link set dev "$BELLO_E2E_CAN_INTERFACE" up
  export BELLO_E2E_HAND_HOST="o6host$$" BELLO_E2E_HAND_PEER="o6peer$$"
  run sudo ip link add "$BELLO_E2E_HAND_HOST" type vxcan peer name "$BELLO_E2E_HAND_PEER"
  trap 'sudo ip link del dev "$BELLO_E2E_HAND_HOST"; sudo ip link del dev "$BELLO_E2E_CAN_INTERFACE"' EXIT
  run sudo ip link set dev "$BELLO_E2E_HAND_HOST" up
  run sudo ip link set dev "$BELLO_E2E_HAND_PEER" up
  run cargo e2e-vcan
  run cargo test --locked -p bello-hardwared --lib vcan_confirms_own_writes_and_delivers_peer_frames -- --ignored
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
  run cargo test --locked -p bello-hardware-e2e --test sim_can_motion
  run cargo build --locked --release
  run python scripts/package-desktop.py --platform "$platform" --output-dir "$output"
  if [[ -n ${BELLO_DESKTOP_OUTPUT:-} ]]; then
    mkdir -p "$BELLO_DESKTOP_OUTPUT"
    run cp "$output/bello-desktop-$platform.zip" "$BELLO_DESKTOP_OUTPUT/"
  fi
}

if [[ $# == 0 ]]; then
  case "$host" in
    linux) set -- workspace can desktop ;;
    macos) set -- workspace desktop ;;
    windows) set -- desktop ;;
  esac
fi
for suite in "$@"; do
  case "$suite" in
    workspace) [[ $host != windows ]] || { echo 'workspace requires Linux or macOS' >&2; exit 2; } ;;
    can) [[ $host == linux ]] || { echo 'can requires Linux' >&2; exit 2; } ;;
    desktop) ;;
    *) usage >&2; exit 2 ;;
  esac
done
echo "Running on $host: $*" | tee -a "$log"
case "$host" in
  macos) echo 'The can suite requires Linux.' | tee -a "$log" ;;
  windows) echo 'The workspace suite requires Linux or macOS. The can suite requires Linux.' | tee -a "$log" ;;
esac
for suite in "$@"; do
  "$suite"
done
echo "Passed on $host: $*" | tee -a "$log"

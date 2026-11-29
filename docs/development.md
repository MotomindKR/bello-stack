# Development guide

## Nix and direnv

The full workspace and vCAN tests run on Linux. For native executable builds on
Linux, macOS, and Windows, see [desktop builds](desktop.md).

Enter the development shell with direnv or Nix:

```sh
direnv allow
```

or explicitly:

```sh
nix develop
```

The shell places Cargo artifacts under
`${XDG_CACHE_HOME:-$HOME/.cache}/bello-stack/cargo-target`, keeping the repository
and Nix source snapshots small.

## Protobuf toolchain policy

The API crates need `protoc` on `PATH`. The Nix shell supplies it.
After editing a `.proto`, run Buf and rebuild its producers and clients.
The hardware API and configuration can change incompatibly.

The `bello-hardware-api` Python distribution includes the generated bindings.
Its wheel installs without a protobuf compiler. Regenerate the bindings after
each contract change and review the SDK conversions.

```sh
python components/bello-hardware-api/bindings/python/api/scripts/generate_proto.py
```

## Normal checks

From the repository root, run the full test entry point:

```sh
nix develop --command scripts/test.sh
```

On Linux this runs the workspace, virtual CAN, and native desktop suites. The
workspace covers Rust, MuJoCo, camera streaming, protobuf regeneration, Python
clients, mesh tooling, and wheel installation. The CAN suite uses sudo to set up
disposable virtual interfaces and runs the hand tests in a private network
namespace. The desktop suite builds a release archive and runs its packaged daemon.

Use `scripts/test.sh workspace` for the unprivileged workspace suite, or
`scripts/test.sh --help` for individual checks. macOS runs the workspace and
desktop suites and requires MuJoCo 3.12.0 for simulation. On Windows use Git
Bash and the native build prerequisites to run `scripts/test.sh desktop`.
Set `BELLO_DESKTOP_OUTPUT` to a directory to retain the desktop zip. Each run
prints its transcript path. Building the test environments and installing wheel
dependencies may use the network.

The scheduled upstream firmware comparison can be run separately with
`scripts/test.sh firmware` and an authenticated GitHub CLI.

Configuration-only validation is quick and does not open
hardware:

```sh
cargo run -p bello-hardwared -- \
  --check --config components/bello-hardwared/config/bello.yaml
cargo run -p bello-hardwared -- \
  --check --config components/bello-hardwared/config/milly-sim.yaml
cargo run --manifest-path components/motor-emulator/Cargo.toml -- --check
```

Do not hide warnings or make host hardware a prerequisite for ordinary unit and
workspace tests. Test behavior, protocol semantics, safety invariants, and
parsing boundaries. The URDF and hardware descriptions own joint geometry, limits,
and wiring. Exercise the description parser and kinematics with small test
fixtures. Use the daemon's `--check` command to validate a shipped profile.

For individual gRPC journeys, commands and expected results, see the
[Bello verification feature map](../.agents/skills/verify-bello/features/README.md).

## Host-vcan integration test

Run `cargo e2e` for gRPC and simulated motor behavior, including faults, recovery,
and coupled joints on two buses. These tests run in the normal workspace suite
without creating network interfaces. The fault scenario also runs the Python
client from the repository's development shell.

Run the Linux SocketCAN suite in the development shell with `scripts/test.sh can`.
For a manual run on an existing isolated vCAN interface, set
`BELLO_E2E_CAN_INTERFACE` and run `cargo e2e-vcan`.

To measure command-to-CAN and feedback-to-telemetry latency:

```sh
cargo test --release -p bello-hardware-e2e --test vcan \
  grpc_can_latency_distribution -- --ignored --nocapture
```

Set `BELLO_LATENCY_SAMPLES` and `BELLO_LATENCY_CONTROL_RATE_HZ` to change the
sample count and control frequency.

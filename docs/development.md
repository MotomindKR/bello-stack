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

## Testing

From the repository root run `nix develop --command scripts/test.sh`. In an
active development shell, run `scripts/test.sh` directly. The runner prints the
suites selected for this host and the path to a transcript that survives cleanup.

| Suite | What it runs | Host requirements |
| --- | --- | --- |
| `workspace` | Rust and Python tests, simulated hardware and camera E2E, protobuf, lint, and Python package installation | Linux Nix shell or macOS with [MuJoCo 3.12.0](../components/bello-sim/README.md) |
| `can` | Hardwared and hand-driver checks on disposable kernel CAN interfaces | Linux with sudo, vcan, and vxcan |
| `desktop` | Portable component tests, release archive build, and packaged-daemon smoke test | Linux, macOS, or Windows Git Bash with [native build dependencies](desktop.md) |

With no arguments, Linux runs all three suites, macOS runs workspace and desktop,
and Windows runs desktop. To reproduce one job, pass the same suites as CI,
for example `scripts/test.sh workspace can`. Set `BELLO_DESKTOP_OUTPUT` to
retain the desktop zip.

Use the test name Cargo prints to rerun a failure. For example:

```sh
cargo test -p bello-hardware-e2e --test sim_can control_fault_and_recovery
```

The workspace suite builds `bello-sim` before Cargo discovers the camera tests.
To run just that target, run `cargo build -p bello-sim` first, then run
`cargo test -p bello-hardware-e2e --features camera-tests --test cameras`.

For a latency measurement, set `BELLO_E2E_CAN_INTERFACE` to an isolated Linux
vCAN interface and run:

```sh
cargo test --release -p bello-hardware-e2e --test vcan grpc_can_latency_distribution -- --ignored --nocapture
```

`BELLO_LATENCY_SAMPLES` and `BELLO_LATENCY_CONTROL_RATE_HZ` set the sample
count and control frequency. The [scheduled firmware check](../.github/workflows/motor-firmware.yml)
compares bundled hashes to the latest upstream release separately.

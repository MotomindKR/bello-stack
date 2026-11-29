#!/usr/bin/env python3
"""Regenerate the Python hardware API from the canonical proto."""

from __future__ import annotations

import argparse
import filecmp
import subprocess
import sys
import tempfile
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1]
SCHEMAS = PACKAGE.parents[2] / "proto" / "bello"
OUTPUT = PACKAGE / "src" / "bello_hardware_api"


def generate(name: str, output: Path) -> None:
    proto = SCHEMAS / name / "v1" / f"{name}.proto"
    output.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        [
            sys.executable,
            "-m",
            "grpc_tools.protoc",
            f"--proto_path={proto.parent}",
            f"--python_out={output}",
            f"--pyi_out={output}",
            f"--grpc_python_out={output}",
            proto.name,
        ],
        cwd=proto.parent,
        check=True,
    )

    protobuf_module = output / f"{name}_pb2.py"
    generated = protobuf_module.read_text()
    protobuf_module.write_text(
        generated.replace(f"'{name}_pb2', _globals", "__name__, _globals")
    )

    grpc_module = output / f"{name}_pb2_grpc.py"
    generated = grpc_module.read_text()
    generated = generated.replace(
        f"import {name}_pb2 as {name}__pb2",
        f"from . import {name}_pb2 as {name}__pb2",
    )
    grpc_module.write_text("# mypy: ignore-errors\n" + generated)

    protobuf_stubs = output / f"{name}_pb2.pyi"
    protobuf_stubs.write_text("# mypy: ignore-errors\n" + protobuf_stubs.read_text())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--check", action="store_true", help="compare without modifying the checkout"
    )
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as temporary:
        output = Path(temporary) if args.check else OUTPUT
        for service in ("hardware", "camera"):
            generate(service, output)
        if args.check:
            expected = {p.name for p in output.iterdir()}
            tracked = {p.name for p in OUTPUT.glob("*_pb2*") if p.is_file()}
            if expected != tracked:
                sys.exit(
                    f"Generated binding filenames differ: {sorted(expected ^ tracked)}"
                )
            for name in sorted(expected):
                if not filecmp.cmp(output / name, OUTPUT / name, shallow=False):
                    sys.exit(f"Generated binding differs: {OUTPUT / name}")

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
SCHEMAS = PACKAGE.parents[2] / "proto"
OUTPUT = PACKAGE / "src" / "bello_hardware_api"
PROTOS = tuple(
    Path("bello", name, "v1", f"{name}.proto") for name in ("hardware", "camera")
)


def generate(generated: Path, output: Path) -> None:
    generated.mkdir()
    output.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        [
            sys.executable,
            "-m",
            "grpc_tools.protoc",
            f"--proto_path={SCHEMAS}",
            f"--python_out={generated}",
            f"--pyi_out={generated}",
            f"--grpc_python_out={generated}",
            *(str(proto) for proto in PROTOS),
        ],
        cwd=SCHEMAS,
        check=True,
    )

    # Keep the public modules flat even though protoc generates a package tree.
    for source in generated.rglob("*_pb2*"):
        contents = source.read_text()
        for proto in PROTOS:
            package = ".".join(proto.parent.parts)
            contents = contents.replace(
                f"from {package} import {proto.stem}_pb2",
                f"from . import {proto.stem}_pb2",
            )
        if source.name.endswith("_pb2.py"):
            module = ".".join(source.relative_to(generated).with_suffix("").parts)
            contents = contents.replace(f"'{module}', _globals", "__name__, _globals")
        else:
            contents = "# mypy: ignore-errors\n" + contents
        (output / source.name).write_text(contents)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--check", action="store_true", help="compare without modifying the checkout"
    )
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as temporary:
        scratch = Path(temporary)
        output = scratch / "flat" if args.check else OUTPUT
        generate(scratch / "generated", output)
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

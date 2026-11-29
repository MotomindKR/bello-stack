"""Check the Python SDK distributions built from this checkout."""

import subprocess
import sys
import tarfile
import zipfile
from email import message_from_bytes
from pathlib import Path

root = Path(__file__).resolve().parents[1]
scratch = Path(sys.argv[1])
license_text = (root / "LICENSE").read_bytes()
wheels = []
for name in ("api", "client"):
    source = root / "components/bello-hardware-api/bindings/python" / name
    output = scratch / name
    assert (source / "LICENSE").read_bytes() == license_text
    subprocess.run(
        [sys.executable, "-m", "hatchling", "build", "-d", output],
        cwd=source,
        check=True,
    )
    (sdist,) = output.glob("*.tar.gz")
    (wheel,) = output.glob("*.whl")
    wheels.append(wheel)
    with tarfile.open(sdist) as archive:
        (license_file,) = [
            m for m in archive.getmembers() if m.name.endswith("/LICENSE")
        ]
        (metadata_file,) = [
            m for m in archive.getmembers() if m.name.endswith("/PKG-INFO")
        ]
        assert archive.extractfile(license_file).read() == license_text
        sdist_metadata = archive.extractfile(metadata_file).read()
    with zipfile.ZipFile(wheel) as archive:
        (license_file,) = [
            n for n in archive.namelist() if n.endswith("/licenses/LICENSE")
        ]
        (metadata_file,) = [
            n for n in archive.namelist() if n.endswith(".dist-info/METADATA")
        ]
        assert archive.read(license_file) == license_text
        wheel_metadata = archive.read(metadata_file)
    for blob in (sdist_metadata, wheel_metadata):
        metadata = message_from_bytes(blob)
        assert metadata["License-Expression"] == "MIT"
        assert "LICENSE" in metadata.get_all("License-File", [])
        assert "Private :: Do Not Upload" in metadata.get_all("Classifier", [])

venv = scratch / "client-venv"
subprocess.run(["uv", "venv", "--python", sys.executable, venv], check=True)
python = venv / "bin/python"
for wheel, probe in zip(
    wheels,
    [
        (
            "import grpc; from bello_hardware_api import hardware_pb2, hardware_pb2_grpc; "
            "hardware_pb2.ListHardwareRequest(); "
            "hardware_pb2_grpc.HardwareServiceStub(grpc.insecure_channel('localhost:50051'))"
        ),
        "from bello_hardware import Robot",
    ],
    strict=True,
):
    subprocess.run(["uv", "pip", "install", "--python", python, wheel], check=True)
    subprocess.run([python, "-I", "-c", probe], cwd=scratch, check=True)

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from typing import Any

import grpc  # type: ignore[import-untyped]
import pytest
from bello_hardware_api import hardware_pb2 as proto
from bello_hardware_api import hardware_pb2_grpc

from bello_hardware import Robot
from bello_hardware.errors import ProtocolError
from bello_hardware.power import _validate_sample

from .conftest import FakeHardware


@pytest.mark.parametrize("boards", [(), ("power", "power")])
def test_read_power_uses_telemetry_without_control_or_state_frame(
    boards: tuple[str, ...],
) -> None:
    class BoardHardware(FakeHardware):
        def ListHardware(self, request: Any, context: Any) -> proto.ListHardwareResponse:
            response = proto.ListHardwareResponse()
            response.CopyFrom(super().ListHardware(request, context))
            response.serial_devices.add(name="power_serial", port="/dev/ttyPOWER", baud_rate=921600)
            response.power_boards.add(
                name="power",
                serial_device="power_serial",
                profile="agx",
                stale_timeout_ms=3000,
                sync_period_ms=1000,
            )
            return response

        def WatchTelemetry(self, request: Any, context: Any) -> Any:
            assert request.include_power_boards and list(request.power_boards) == ["power"]
            yield proto.WatchTelemetryResponse(
                power_board=proto.PowerBoardTelemetry(
                    board_name="power",
                    connection_generation=2,
                    samples=[
                        proto.PowerBoardSample(
                            sequence=255,
                            sample_age_ms=4000,
                            battery=proto.PowerBattery(
                                voltage_v=48.5, current_a=-1.25, soc_percent=73
                            ),
                        )
                    ],
                )
            )

    service = BoardHardware()
    server = grpc.server(ThreadPoolExecutor(max_workers=2))
    hardware_pb2_grpc.add_HardwareServiceServicer_to_server(service, server)  # type: ignore[no-untyped-call]
    port = server.add_insecure_port("127.0.0.1:0")
    server.start()
    try:
        with Robot.connect(f"http://127.0.0.1:{port}") as robot:
            (snapshot,) = robot.read_power(boards=boards, timeout=1)
            assert snapshot.connection_generation == 2
            assert snapshot.samples[0].kind == "battery"
            assert snapshot.samples[0].reading == proto.PowerBattery(
                voltage_v=48.5, current_a=-1.25, soc_percent=73
            )
            assert snapshot.is_stale(snapshot.samples[0])
            assert service.command_count == 0 and service.state_frame_calls == 0
            with pytest.raises(ValueError, match="unknown"):
                robot.read_power(boards=("missing",))
    finally:
        server.stop(0).wait()


@pytest.mark.parametrize(
    "sample",
    [
        proto.PowerBoardSample(),
        proto.PowerBoardSample(sequence=256, tick_count=1),
        proto.PowerBoardSample(battery=proto.PowerBattery(soc_percent=101)),
        proto.PowerBoardSample(battery=proto.PowerBattery(voltage_v=float("nan"))),
        proto.PowerBoardSample(iwc=proto.PowerIwc()),
        proto.PowerBoardSample(local_rails=proto.PowerLocalRails()),
    ],
)
def test_invalid_power_samples_are_rejected(sample: proto.PowerBoardSample) -> None:
    with pytest.raises(ProtocolError):
        _validate_sample(sample)


@pytest.mark.parametrize(
    "sample",
    [
        proto.PowerBoardSample(battery=proto.PowerBattery(voltage_v=24, current_a=1)),
        proto.PowerBoardSample(battery=proto.PowerBattery(soc_percent=0)),
        proto.PowerBoardSample(battery=proto.PowerBattery(soc_percent=100)),
        proto.PowerBoardSample(gpi=proto.PowerGpi()),
        proto.PowerBoardSample(sequence=255, tick_count=1),
    ],
)
def test_valid_power_samples_are_accepted(sample: proto.PowerBoardSample) -> None:
    assert _validate_sample(sample) == sample.WhichOneof("reading")

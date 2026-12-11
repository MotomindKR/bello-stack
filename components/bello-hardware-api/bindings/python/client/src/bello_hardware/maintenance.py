from __future__ import annotations

from typing import TYPE_CHECKING, Literal

from bello_hardware_api import hardware_pb2 as proto
from bello_hardware_api import hardware_pb2_grpc

from .errors import ProtocolError

if TYPE_CHECKING:
    from .robot import Robot

MaintenanceKind = Literal["zero", "firmware"]


class MotorMaintenance:
    """Manage a stopped motor by its daemon-issued operation ID."""

    def __init__(self, robot: Robot) -> None:
        self._robot = robot
        self._stub = hardware_pb2_grpc.MotorConfigurationServiceStub(  # type: ignore[no-untyped-call]
            robot._channel
        )

    def prepare(self, motor: str, kind: MaintenanceKind) -> str:
        self._robot._ensure_open()
        if kind == "zero":
            wire_kind = proto.MOTOR_CONFIGURATION_KIND_ZERO
        elif kind == "firmware":
            wire_kind = proto.MOTOR_CONFIGURATION_KIND_FIRMWARE
        else:
            raise ValueError("maintenance kind must be 'zero' or 'firmware'")
        reply: proto.PrepareMotorConfigurationResponse = self._robot._unary(
            "prepare motor configuration",
            self._stub.PrepareMotorConfiguration,
            proto.PrepareMotorConfigurationRequest(motor=motor, kind=wire_kind),
        )
        if not reply.id:
            raise ProtocolError("daemon returned an empty maintenance operation ID")
        return reply.id

    def status(self, operation_id: str) -> proto.GetMotorConfigurationResponse:
        self._robot._ensure_open()
        reply: proto.GetMotorConfigurationResponse = self._robot._unary(
            "get motor configuration",
            self._stub.GetMotorConfiguration,
            proto.GetMotorConfigurationRequest(id=operation_id),
        )
        if reply.id != operation_id:
            raise ProtocolError("daemon returned a different maintenance operation ID")
        return reply

    def commit(self, operation_id: str) -> None:
        """Start the write. If the reply is lost, retrieve status using the same ID."""
        self._robot._ensure_open()
        self._robot._unary(
            "commit motor configuration",
            self._stub.CommitMotorConfiguration,
            proto.CommitMotorConfigurationRequest(id=operation_id),
        )

    def cancel(self, operation_id: str) -> None:
        self._robot._ensure_open()
        self._robot._unary(
            "cancel motor configuration",
            self._stub.CancelMotorConfiguration,
            proto.CancelMotorConfigurationRequest(id=operation_id),
        )

from __future__ import annotations

import math
import time
from collections.abc import Sequence
from typing import TYPE_CHECKING

import grpc  # type: ignore[import-untyped]
from bello_hardware_api import hardware_pb2 as proto

from ._inventory import MotorGroup
from .errors import ProtocolError, rpc_error
from .types import (
    HardwareStateFrame,
    Motor,
    Quaternion,
    StateFrameGroup,
    StateFrameImu,
    StateFrameMotor,
    Vector3,
)

if TYPE_CHECKING:
    from ._inventory import _GroupDefinition
    from .robot import Robot

_STATE_FRAME_RETRY_SECONDS = 0.01


def _read_state_frame(
    robot: Robot,
    *,
    groups: Sequence[MotorGroup],
    imus: Sequence[str] | None,
    timeout: float | None,
) -> HardwareStateFrame:
    if timeout is not None and (not math.isfinite(timeout) or timeout <= 0.0):
        raise ValueError("state frame timeout must be positive and finite")
    inventory = robot.inventory
    selected: dict[int, _GroupDefinition] = {}
    for group in groups:
        if not isinstance(group, MotorGroup):
            raise TypeError("state frame groups must be MotorGroup handles")
        if group._robot is not robot:
            raise ValueError(f"motor group {group.name!r} belongs to another robot connection")
        current = inventory._definitions.get(group.name)
        if current is None or current.layout_fingerprint != group.layout_fingerprint:
            raise ProtocolError(f"unknown or changed layout for group {group.name!r}")
        selected[current.group_id] = current
    layouts = selected or inventory._group_ids
    expected_imus = {imu.name for imu in inventory.imus} if imus is None else set(imus)
    request = proto.GetStateFrameRequest(
        group_ids=list(selected), imus=imus or (), exclude_imus=imus is not None and not imus
    )

    timeout_seconds = robot._rpc_timeout if timeout is None else timeout
    deadline = time.monotonic() + timeout_seconds
    request_started_ns = time.monotonic_ns()
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            raise TimeoutError("timed out waiting for complete hardware state")
        try:
            response = robot._stub.GetStateFrame(request, timeout=remaining)
            break
        except grpc.RpcError as error:
            if error.code() == grpc.StatusCode.DEADLINE_EXCEEDED:
                raise TimeoutError("timed out waiting for complete hardware state") from error
            if error.code() != grpc.StatusCode.FAILED_PRECONDITION:
                raise rpc_error("get state frame", error) from error
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TimeoutError("timed out waiting for complete hardware state") from error
            time.sleep(min(_STATE_FRAME_RETRY_SECONDS, remaining))
    received_ns = time.monotonic_ns()
    return _decode_frame(
        response,
        layouts=layouts,
        expected_imus=expected_imus,
        received_monotonic_ns=received_ns,
        round_trip_ns=max(0, received_ns - request_started_ns),
    )


def _decode_frame(
    response: proto.GetStateFrameResponse,
    *,
    layouts: dict[int, _GroupDefinition],
    expected_imus: set[str],
    received_monotonic_ns: int,
    round_trip_ns: int,
) -> HardwareStateFrame:
    groups = []
    for group in response.groups:
        layout = layouts.get(group.group_id)
        if layout is None or group.layout_fingerprint != layout.layout_fingerprint:
            raise ProtocolError(f"unknown or changed layout for group ID {group.group_id}")
        if len(group.motors) != len(layout.motors):
            raise ProtocolError(f"incomplete motor frame for {layout.name!r}")
        samples = tuple(
            _decode_motor(sample, configured)
            for sample, configured in zip(group.motors, layout.motors, strict=True)
        )
        groups.append(_decode_group(group, layout.name, samples))
    _require_complete(
        "group", [group.group for group in groups], {g.name for g in layouts.values()}
    )
    _require_complete("IMU", [imu.imu_name for imu in response.imus], expected_imus)

    return HardwareStateFrame(
        captured_monotonic_ns=response.captured_monotonic_ns,
        received_monotonic_ns=received_monotonic_ns,
        round_trip_ns=round_trip_ns,
        imus=tuple(_decode_imu(imu) for imu in response.imus),
        groups=tuple(groups),
        oldest_sample_age_ns=response.oldest_sample_age_ns,
        sample_span_ns=response.sample_span_ns,
    )


def _decode_motor(motor: proto.StateMotor, configured: Motor) -> StateFrameMotor:
    return StateFrameMotor(
        sample_monotonic_ns=motor.sample_monotonic_ns,
        sample_age_ns=motor.sample_age_ns,
        motor=configured.name,
        coordinate=configured.coordinate,
        position=motor.position,
        velocity=motor.velocity,
        torque=motor.torque,
        temperature=motor.temperature,
        fault_bits=motor.fault_bits,
        mode_status=motor.mode_status,
    )


def _decode_group(
    group: proto.StateGroup, name: str, motors: tuple[StateFrameMotor, ...]
) -> StateFrameGroup:
    return StateFrameGroup(
        sample_monotonic_ns=group.sample_monotonic_ns,
        sample_age_ns=group.sample_age_ns,
        group=name,
        motors=motors,
        state=group.state,
        detail=group.detail,
        cause=group.cause,
        command_count=group.command_count,
        control_tick=group.control_tick,
        jitter_us=group.jitter_us,
    )


def _decode_imu(imu: proto.StateImu) -> StateFrameImu:
    if not (
        imu.HasField("orientation")
        and imu.HasField("angular_velocity")
        and imu.HasField("linear_acceleration")
    ):
        raise ProtocolError(f"state frame IMU {imu.imu_name!r} is incomplete")
    return StateFrameImu(
        sample_monotonic_ns=imu.sample_monotonic_ns,
        sample_age_ns=imu.sample_age_ns,
        imu=imu.imu_name,
        orientation=Quaternion(
            imu.orientation.x,
            imu.orientation.y,
            imu.orientation.z,
            imu.orientation.w,
        ),
        angular_velocity=Vector3(
            imu.angular_velocity.x,
            imu.angular_velocity.y,
            imu.angular_velocity.z,
        ),
        linear_acceleration=Vector3(
            imu.linear_acceleration.x,
            imu.linear_acceleration.y,
            imu.linear_acceleration.z,
        ),
        device_timestamp_ms=imu.device_timestamp_ms,
    )


def _require_complete(kind: str, received: list[str], expected: set[str]) -> None:
    actual = set(received)
    if len(received) != len(actual):
        raise ProtocolError(f"state frame contains duplicate {kind} entries")
    if actual != expected:
        raise ProtocolError(
            f"state frame {kind} set is incomplete: missing={sorted(expected - actual)}, "
            f"unexpected={sorted(actual - expected)}"
        )

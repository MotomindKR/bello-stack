from __future__ import annotations

import contextlib
import gc
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from typing import cast

import grpc  # type: ignore[import-untyped]
import pytest
from bello_hardware_api import hardware_pb2 as proto

from bello_hardware import (
    AcknowledgementError,
    CommandQueueFullError,
    CommandRejectedError,
    ControlRequestError,
    ControlState,
    CoordinateTarget,
    HandMode,
    HandSample,
    InvalidSessionStateError,
    InvalidTargetError,
    InventoryError,
    LeaseLostError,
    ProtocolError,
    RequestError,
    Robot,
)

from .conftest import RunningServer


def frame(position: float = 0.0) -> list[CoordinateTarget]:
    return [
        CoordinateTarget(position=position, kp=20.0, kd=1.0),
        CoordinateTarget(position=-position, kp=20.0, kd=1.0),
    ]


def assert_control_state(actual: ControlState, expected: ControlState) -> None:
    assert actual is expected


def test_refresh_replaces_inventory_and_retains_existing_handles(
    hardware_server: RunningServer,
) -> None:
    with Robot.connect(hardware_server.endpoint) as robot:
        original = robot.inventory
        group = robot.group("leg")
        hardware_server.service.inventory.motors[0].coordinate = "updated_hip"
        hardware_server.service.inventory.groups[0].layout_fingerprint = b"x" * 32
        hardware_server.service.inventory.inventory_fingerprint = b"j" * 32
        with pytest.raises(RequestError) as stale:
            robot.state_frame(groups=(group,), timeout=5.0)
        assert stale.value.code == "ABORTED"
        stale_calls = hardware_server.service.state_frame_calls

        updated = robot.refresh_inventory()

        assert updated is robot.inventory
        assert "hip" in group.coordinates
        assert "updated_hip" in robot.group("leg").coordinates
        with pytest.raises(ProtocolError, match="layout"):
            robot.state_frame(groups=(group,))
        assert hardware_server.service.state_frame_calls == stale_calls
        assert "updated_hip" in {motor.coordinate for motor in robot.state_frame().groups[0].motors}
        assert "hip" in {motor.coordinate for motor in original.motors}

        hardware_server.service.inventory_failure = grpc.StatusCode.UNAVAILABLE
        with pytest.raises(RequestError) as failed:
            robot.refresh_inventory()
        assert failed.value.code == "UNAVAILABLE"
        assert robot.inventory is updated

        hardware_server.service.inventory_failure = None
        hardware_server.service.inventory.motors[0].ClearField("address")
        with pytest.raises(InventoryError):
            robot.refresh_inventory()
        assert robot.inventory is updated


def test_state_frame_resolves_current_id_for_unchanged_layout(
    hardware_server: RunningServer,
) -> None:
    service = hardware_server.service
    with Robot.connect(hardware_server.endpoint) as robot:
        group = robot.group()
        service.inventory.groups[0].group_id = 13
        robot.refresh_inventory()

        frame = robot.state_frame(groups=(group,), imus=())
        assert tuple(service.state_frame_request.group_ids) == (13,)
        assert tuple(motor.coordinate for motor in frame.groups[0].motors) == group.coordinates


def test_state_frame_rejects_group_from_another_robot(hardware_server: RunningServer) -> None:
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        Robot.connect(hardware_server.endpoint) as other_robot,
        pytest.raises(ValueError, match="another robot connection"),
    ):
        robot.state_frame(groups=(other_robot.group(),))
    assert hardware_server.service.state_frame_calls == 0


def test_observations_and_commands_follow_advertised_slots(hardware_server: RunningServer) -> None:
    service = hardware_server.service
    service.inventory.groups[0].motor_ids.reverse()
    with Robot.connect(hardware_server.endpoint) as robot:
        group = robot.group()
        assert group.coordinates == ("knee", "hip")
        snapshot = robot.state_frame(groups=(group,), imus=())
        assert tuple(service.state_frame_request.group_ids) == (7,)
        assert tuple(motor.coordinate for motor in snapshot.groups[0].motors) == group.coordinates
        assert snapshot.imus == ()
        with pytest.raises(InvalidTargetError, match="layout"):
            group.acquire_control("policy", expected_layout=b"x" * 32)
        assert service.state == proto.GROUP_STATE_IDLE
        with group.acquire_control("policy", expected_layout=group.layout_fingerprint) as control:
            control.enable()
            control.start(
                [
                    CoordinateTarget(
                        position=0.25, velocity=0.5, torque_feedforward=-1.0, kp=20, kd=1
                    ),
                    CoordinateTarget(position=-0.25),
                ]
            )
            control.submit(frame(-0.5)).result()
        assert service.start_targets == (
            proto.MotorTarget(position=0.25, velocity=0.5, torque_feedforward=-1.0, kp=20, kd=1),
            proto.MotorTarget(position=-0.25),
        )
        assert service.last_targets == (-0.5, 0.5)


def test_hand_samples_and_one_shot_command(hardware_server: RunningServer) -> None:
    service = hardware_server.service
    axes = ("thumb_pitch", "thumb_yaw", "index", "middle", "ring", "pinky")
    service.inventory.hands.add(
        name="test_hand", group="leg", axes=axes, mode=proto.HAND_MODE_CONTROL
    )
    with Robot.connect(hardware_server.endpoint) as robot:
        (hand,) = robot.inventory.hands
        assert (hand.axes, hand.mode) == (axes, HandMode.HAND_MODE_CONTROL)
        with pytest.raises(RequestError) as missing:
            robot.hand_state("unknown")
        assert missing.value.code == "NOT_FOUND"

        service.hand_state.captured_monotonic_ns = 100
        service.hand_state.faults.CopyFrom(
            proto.HandSample(values=bytes([0, 0, 0, 0, 0, 1]), received_monotonic_ns=30, stale=True)
        )
        state = robot.hand_state(hand.name)
        assert state.positions is None
        assert state.faults == HandSample(bytes([0, 0, 0, 0, 0, 1]), 30, True)
        assert state.captured_monotonic_ns == 100

        service.hand_state.positions.CopyFrom(
            proto.HandSample(values=bytes([255, 0, 0, 0, 0, 0]), received_monotonic_ns=99)
        )
        assert robot.hand_state(hand.name).positions == HandSample(
            bytes([255, 0, 0, 0, 0, 0]), 99, False
        )
        positions = bytes([0, 1, 2, 3, 128, 255])
        with robot.group(hand.group).acquire_control("test") as control:
            with pytest.raises(InvalidSessionStateError):
                control.set_hand_positions(hand.name, positions, valid_for=0.1)
            control.enable()
            control.start(frame())
            control.set_hand_positions(hand.name, positions, valid_for=0.1001)
            with pytest.raises(ControlRequestError) as failed:
                control.set_hand_positions("unknown", positions, valid_for=0.1)
            assert failed.value.code == "NOT_FOUND"
            control.damp()
            with pytest.raises(InvalidSessionStateError):
                control.set_hand_positions(hand.name, positions, valid_for=0.1)
        assert [request.name for request in service.hand_commands] == [hand.name, "unknown"]
        request = service.hand_commands[0]
        assert (request.positions, request.lease_token, request.valid_for_ms) == (
            positions,
            service.token,
            101,
        )


def test_control_lifecycle_operations_send_separate_rpcs(hardware_server: RunningServer) -> None:
    service = hardware_server.service
    expected = [
        "AcquireLease",
        "EnableGroup",
        "StartControl",
        "StopControl",
        "DisableGroup",
        "ReleaseLease",
    ]
    with Robot.connect(hardware_server.endpoint) as robot:
        assert robot.inventory.group_names == ("leg",)
        group = robot.group("leg")
        assert group.coordinates == ("hip", "knee")
        assert group.motors[0].limits.torque_max == 60.0
        assert robot.inventory.imus[0].source_frame == "imu_sensor_link"
        assert robot.inventory.imus[0].output_frame == "imu_link"

        with group.acquire_control("pytest") as control:
            assert service.lifecycle_calls == expected[:1]
            with pytest.raises(InvalidSessionStateError):
                control.submit(frame())
            with pytest.raises(InvalidSessionStateError):
                control.start(frame())
            assert service.lifecycle_calls == expected[:1]
            control.enable()
            assert_control_state(control.session_state, ControlState.DAMPED)
            assert service.lifecycle_calls == expected[:2]
            control.start(frame())
            assert_control_state(control.session_state, ControlState.RUNNING)
            assert service.lifecycle_calls == expected[:3]
            control.submit(frame(0.2)).result()
            control.damp()
            assert_control_state(control.session_state, ControlState.DAMPED)
            assert service.lifecycle_calls == expected[:4]
            control.disable()
            assert_control_state(control.session_state, ControlState.READY)
            assert service.lifecycle_calls == expected[:5]

    assert service.command_count == 2
    assert service.lifecycle_calls == expected
    assert service.state == proto.GROUP_STATE_IDLE


@pytest.mark.parametrize(("seconds", "milliseconds"), [(0.0005, 1), (0.0015, 2), (2.007, 2007)])
def test_command_validity_rounds_up_on_the_wire(
    hardware_server: RunningServer,
    seconds: float,
    milliseconds: int,
) -> None:
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest", command_validity=seconds) as control,
    ):
        control.enable()
        control.start(frame())
        assert hardware_server.service.start_valid_for_ms == milliseconds


@pytest.mark.parametrize(
    ("state", "expected"),
    [
        (proto.GROUP_STATE_IDLE, proto.GROUP_STATE_IDLE),
        (proto.GROUP_STATE_DAMPED, proto.GROUP_STATE_DAMPED),
        (proto.GROUP_STATE_RUNNING, proto.GROUP_STATE_DAMPED),
        (proto.GROUP_STATE_FAULT, proto.GROUP_STATE_FAULT),
    ],
)
def test_release_sends_no_control_transition(
    hardware_server: RunningServer, state: proto.GroupState, expected: proto.GroupState
) -> None:
    service = hardware_server.service
    with Robot.connect(hardware_server.endpoint) as robot:
        control = robot.group("leg").acquire_control("pytest")
        if state in (proto.GROUP_STATE_DAMPED, proto.GROUP_STATE_RUNNING):
            control.enable()
            control.start(frame())
            if state == proto.GROUP_STATE_DAMPED:
                control.damp()
        elif state == proto.GROUP_STATE_FAULT:
            service.state = state
        assert service.state == state
        call_count = len(service.lifecycle_calls)
        control.release()
        control.release()

        assert control.session_state is ControlState.CLOSED

    assert service.state == expected
    assert service.lifecycle_calls[call_count:] == ["ReleaseLease"]


@pytest.mark.parametrize("exit_session_context", [False, True], ids=["robot", "session"])
def test_context_cleanup_releases_running_control(
    hardware_server: RunningServer, exit_session_context: bool
) -> None:
    service = hardware_server.service
    with Robot.connect(hardware_server.endpoint) as robot:
        control = robot.group().acquire_control("pytest")
        control.enable()
        control.start(frame())
        if exit_session_context:
            with control:
                pass

    assert control.session_state is ControlState.CLOSED
    assert service.state == proto.GROUP_STATE_DAMPED
    assert service.lifecycle_calls == [
        "AcquireLease",
        "EnableGroup",
        "StartControl",
        "ReleaseLease",
    ]


def test_recovery_sends_only_recover_group(hardware_server: RunningServer) -> None:
    service = hardware_server.service
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group().acquire_control("pytest") as control,
    ):
        service.state = proto.GROUP_STATE_FAULT
        control.recover()
        assert control.session_state is ControlState.READY
        assert service.state == proto.GROUP_STATE_IDLE
        assert service.lifecycle_calls == ["AcquireLease", "RecoverGroup"]


def test_async_commands_pipeline_before_acknowledgements(
    hardware_server: RunningServer,
) -> None:
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest", max_pending=3) as control,
    ):
        control.enable()
        control.start(frame())
        gate = threading.Event()
        hardware_server.service.command_ack_gate = gate
        try:
            receipts = [control.submit(frame(value)) for value in (0.1, 0.2, 0.3)]
            assert all(not receipt.done() for receipt in receipts)
        finally:
            gate.set()
        for receipt in receipts:
            receipt.result()
            assert receipt.done()
            assert receipt.acknowledgement_latency_ms is not None

    assert hardware_server.service.command_count == 4


@pytest.mark.parametrize("late", [False, True], ids=["on-time", "late"])
def test_async_receipt_uses_acknowledgement_deadline(
    hardware_server: RunningServer, late: bool
) -> None:
    acknowledgement_timeout = 0.25
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control(
            "pytest", acknowledgement_timeout=acknowledgement_timeout
        ) as control,
    ):
        control.enable()
        control.start(frame())
        acknowledge = threading.Event()
        if not late:
            acknowledge.set()
        hardware_server.service.command_ack_gate = acknowledge
        receipt = control.submit(frame(0.1))
        deadline = time.monotonic() + acknowledgement_timeout

        if late:
            time.sleep(acknowledgement_timeout)
            acknowledge.set()

        wait_until = time.monotonic() + 2.0
        while not receipt.done() and time.monotonic() < wait_until:
            time.sleep(0.001)
        assert receipt.done()
        latency_ms = receipt.acknowledgement_latency_ms

        if late:
            assert latency_ms is None
            with pytest.raises(AcknowledgementError):
                receipt.result()
            assert control.session_state is ControlState.UNCERTAIN
        else:
            assert latency_ms is not None and latency_ms < acknowledgement_timeout * 1000
            time.sleep(max(0.0, deadline - time.monotonic()))
            receipt.result()
            assert control.session_state is ControlState.RUNNING
            control.submit(frame(0.2)).result()


@pytest.mark.parametrize("during_start", [False, True], ids=["after-restart", "during-restart"])
def test_closed_stream_receipt_preserves_restarted_control(
    hardware_server: RunningServer, during_start: bool
) -> None:
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control(
            "pytest", acknowledgement_timeout=1.0, rpc_timeout=3.0
        ) as control,
    ):
        control.enable()
        control.start(frame())
        acknowledge = threading.Event()
        hardware_server.service.command_ack_gate = acknowledge
        receipt = control.submit(frame(0.1))
        assert not receipt.done()
        control.damp()
        acknowledge.set()

        if during_start:
            start_called = threading.Event()
            allow_start_reply = threading.Event()
            read_started = threading.Event()

            def pause_start_reply() -> None:
                start_called.set()
                assert allow_start_reply.wait(2.0)

            def read_receipt() -> None:
                read_started.set()
                receipt.result()

            hardware_server.service.before_start_reply = pause_start_reply
            with ThreadPoolExecutor(max_workers=2) as executor:
                restart = executor.submit(control.start, frame())
                try:
                    assert start_called.wait(2.0)
                    result = executor.submit(read_receipt)
                    assert read_started.wait(2.0)
                finally:
                    allow_start_reply.set()
                restart.result(timeout=3.0)
                with pytest.raises(AcknowledgementError):
                    result.result(timeout=3.0)
        else:
            control.start(frame())
            with pytest.raises(AcknowledgementError):
                receipt.result()

        assert control.session_state is ControlState.RUNNING
        control.submit(frame(0.2)).result()


def test_full_queue_rejects_submit_until_acknowledgement(
    hardware_server: RunningServer,
) -> None:
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control(
            "pytest", max_pending=1, acknowledgement_timeout=2
        ) as control,
    ):
        control.enable()
        control.start(frame())
        gate = threading.Event()
        hardware_server.service.command_ack_gate = gate
        receipt = control.submit(frame(0.1))
        try:
            assert not receipt.done()
            with pytest.raises(CommandQueueFullError):
                control.submit(frame(0.2))
        finally:
            gate.set()
        receipt.result()
        control.submit(frame(0.3)).result()
        assert hardware_server.service.command_count == 3


def test_dropped_receipt_timeout_marks_session_uncertain(hardware_server: RunningServer) -> None:
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest", acknowledgement_timeout=0.025) as control,
    ):
        control.enable()
        control.start(frame())
        gate = threading.Event()
        hardware_server.service.command_ack_gate = gate
        try:
            control.submit(frame(0.1))
            until = time.monotonic() + 2
            while control.session_state is ControlState.RUNNING and time.monotonic() < until:
                time.sleep(0.005)
            assert control.session_state is ControlState.UNCERTAIN
        finally:
            gate.set()


@pytest.mark.parametrize(
    "group_state, result, expected",
    [
        (proto.GROUP_STATE_RUNNING, proto.COMMAND_RESULT_UNSAFE, ControlState.UNCERTAIN),
        (proto.GROUP_STATE_DAMPED, proto.COMMAND_RESULT_UNSAFE, ControlState.DAMPED),
        (proto.GROUP_STATE_DAMPED, proto.COMMAND_RESULT_LEASE_LOST, ControlState.UNCERTAIN),
    ],
)
def test_async_rejection_updates_control_before_receipt_is_observed(
    hardware_server: RunningServer,
    group_state: proto.GroupState,
    result: proto.CommandResult,
    expected: ControlState,
) -> None:
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest") as control,
    ):
        control.enable()
        control.start(frame())
        hardware_server.service.next_command_result = result
        hardware_server.service.state = group_state
        receipt = control.submit(frame(0.1))
        until = time.monotonic() + 2
        while control.session_state is ControlState.RUNNING and time.monotonic() < until:
            time.sleep(0.005)
        assert control.session_state is expected
        with pytest.raises(CommandRejectedError) as rejected:
            receipt.result()
        assert rejected.value.result == result
        with pytest.raises(InvalidSessionStateError):
            control.submit(frame(0.2))


@pytest.mark.parametrize("unknown_field", ["result", "state"])
def test_unknown_acknowledgement_makes_session_uncertain(
    hardware_server: RunningServer, unknown_field: str
) -> None:
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest") as control,
    ):
        control.enable()
        control.start(frame())
        if unknown_field == "result":
            hardware_server.service.next_command_result = cast(proto.CommandResult, 1234)
        else:
            hardware_server.service.state = cast(proto.GroupState, 1234)
        with pytest.raises(ProtocolError, match="1234"):
            control.submit(frame()).result()
        assert control.session_state is ControlState.UNCERTAIN
        hardware_server.service.state = proto.GROUP_STATE_DAMPED


def test_lease_is_renewed_in_the_background(hardware_server: RunningServer) -> None:
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest", lease_duration=0.05),
    ):
        time.sleep(0.08)
    assert hardware_server.service.renew_count >= 1


def test_rejected_command_requires_explicit_recovery(
    hardware_server: RunningServer,
) -> None:
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest") as control,
    ):
        control.enable()
        control.start(frame())
        hardware_server.service.next_command_result = proto.COMMAND_RESULT_UNSAFE
        with pytest.raises(CommandRejectedError):
            control.submit(frame(0.1)).result()
        assert control.session_state is ControlState.UNCERTAIN
        with pytest.raises(InvalidSessionStateError):
            control.submit(frame(0.2)).result()


def test_incomplete_frames_fail_before_transmission(hardware_server: RunningServer) -> None:
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest") as control,
        pytest.raises(InvalidTargetError),
    ):
        control.enable()
        control.start([CoordinateTarget(kd=1.0)])
    assert hardware_server.service.command_count == 0


def test_complete_state_frame_uses_one_synchronous_rpc(
    hardware_server: RunningServer,
) -> None:
    with Robot.connect(hardware_server.endpoint) as robot:
        state = robot.state_frame(
            groups=(robot.group(),),
            imus=("body",),
            timeout=1.0,
        )

        assert hardware_server.service.state_frame_calls == 1
        positions = {motor.coordinate: motor.position for motor in state.groups[0].motors}
        assert positions == pytest.approx({"hip": 0.25, "knee": -0.5})
        assert state.imus[0].orientation.w == pytest.approx(1.0)
        assert state.groups[0].state == proto.GROUP_STATE_IDLE
        assert state.groups[0].sample_age_ns == 500
        assert state.oldest_sample_age_ns == 1_000
        assert state.sample_span_ns == 500


@pytest.mark.parametrize("empty", [(), []])
def test_state_frame_can_exclude_configured_imus(
    hardware_server: RunningServer, empty: tuple[str, ...] | list[str]
) -> None:
    with Robot.connect(hardware_server.endpoint) as robot:
        assert robot.state_frame(groups=(), imus=None).imus[0].imu == "body"
        assert not hardware_server.service.state_frame_request.group_ids
        motors_only = robot.state_frame(imus=empty)
        assert motors_only.imus == ()
        assert {motor.coordinate for motor in motors_only.groups[0].motors} == {"hip", "knee"}


def test_state_frame_reports_complete_read_duration(
    hardware_server: RunningServer,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    hardware_server.service.state_frame_incomplete_count = 1
    timestamps = iter((1_000_000, 7_000_000))
    monkeypatch.setattr(
        "bello_hardware.frames.time.monotonic_ns",
        lambda: next(timestamps),
    )
    with Robot.connect(hardware_server.endpoint) as robot:
        state = robot.state_frame(timeout=1.0)

        assert hardware_server.service.state_frame_calls == 2
        assert state.received_monotonic_ns == 7_000_000
        assert state.round_trip_ns == 6_000_000


def test_state_frame_waits_for_complete_daemon_cache(
    hardware_server: RunningServer,
) -> None:
    hardware_server.service.state_frame_incomplete_count = 2
    with Robot.connect(hardware_server.endpoint) as robot:
        state = robot.state_frame(groups=(robot.group("leg"),), imus=("body",), timeout=1.0)

        assert hardware_server.service.state_frame_calls == 3
        assert {motor.coordinate for motor in state.groups[0].motors} == {"hip", "knee"}


def test_state_frame_cache_wait_honors_timeout(
    hardware_server: RunningServer,
) -> None:
    hardware_server.service.state_frame_incomplete_count = 100
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        pytest.raises(TimeoutError, match="complete hardware state"),
    ):
        robot.state_frame(groups=(robot.group("leg"),), imus=("body",), timeout=0.001)


def test_timed_out_state_frame_leaves_no_reference_cycles(
    hardware_server: RunningServer,
) -> None:
    hardware_server.service.state_frame_incomplete_count = 1_000
    with Robot.connect(hardware_server.endpoint) as robot:
        group = robot.group("leg")
        gc.collect()
        gc.set_debug(gc.DEBUG_SAVEALL)
        try:
            for _ in range(3):
                with contextlib.suppress(TimeoutError):
                    robot.state_frame(groups=(group,), imus=("body",), timeout=0.05)
            gc.collect()
            leaked = [item for item in gc.garbage if isinstance(item, grpc.RpcError)]
        finally:
            gc.set_debug(0)
            gc.garbage.clear()

    assert leaked == []


def test_state_frame_transport_unavailable_is_not_retried(
    hardware_server: RunningServer,
) -> None:
    hardware_server.service.state_frame_failure = grpc.StatusCode.UNAVAILABLE
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        pytest.raises(RequestError) as failure,
    ):
        robot.state_frame(groups=(robot.group("leg"),), imus=("body",), timeout=1.0)

    assert failure.value.code == "UNAVAILABLE"
    assert hardware_server.service.state_frame_calls == 1


def test_target_validation() -> None:
    assert CoordinateTarget() == CoordinateTarget(
        position=0.0, velocity=0.0, torque_feedforward=0.0, kp=0.0, kd=0.0
    )
    with pytest.raises(ValueError, match="finite"):
        CoordinateTarget(position=float("nan"), kp=1.0, kd=1.0)
    with pytest.raises(ValueError, match="non-negative"):
        CoordinateTarget(kd=-1.0)
    with pytest.raises(ValueError, match="non-negative"):
        CoordinateTarget(kp=-1.0)


@pytest.mark.parametrize("restarting", [False, True])
@pytest.mark.parametrize("stream_closes", [False, True])
def test_start_waits_for_reply_and_healthy_stream(
    hardware_server: RunningServer, restarting: bool, stream_closes: bool
) -> None:
    service = hardware_server.service
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest") as control,
    ):
        control.enable()
        if restarting:
            control.start(frame())
            control.damp()
        admitted = threading.Event()
        reply = threading.Event()
        close_stream = threading.Event()
        if stream_closes:
            service.close_stream_gate = close_stream

        def delay_reply() -> None:
            admitted.set()
            assert reply.wait(5)

        service.before_start_reply = delay_reply
        with ThreadPoolExecutor(max_workers=1) as executor:
            attempt = executor.submit(control.start, frame())
            try:
                assert admitted.wait(5)
                assert service.state == proto.GROUP_STATE_RUNNING
                assert_control_state(control.session_state, ControlState.UNCERTAIN)
                with pytest.raises(InvalidSessionStateError):
                    control.submit(frame())
                if stream_closes:
                    close_stream.set()
                    assert control._stream is not None
                    control._stream._receiver.join(timeout=2)
                    assert not control._stream._receiver.is_alive()
            finally:
                close_stream.set()
                reply.set()
            if stream_closes:
                with pytest.raises(AcknowledgementError):
                    attempt.result(timeout=3)
                assert control.session_state is ControlState.DAMPED
            else:
                attempt.result(timeout=3)
                control.submit(frame()).result()


def test_acknowledgement_timeout_makes_session_uncertain(
    hardware_server: RunningServer,
) -> None:
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest", acknowledgement_timeout=0.02) as control,
    ):
        control.enable()
        control.start(frame())
        hardware_server.service.command_delay = 0.1
        with pytest.raises(AcknowledgementError):
            control.submit(frame(0.1)).result()
        assert control.session_state is ControlState.UNCERTAIN


def test_unconfirmed_enable_leaves_state_uncertain(hardware_server: RunningServer) -> None:
    hardware_server.service.lose_enable_reply = True
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest") as control,
    ):
        with pytest.raises(ControlRequestError):
            control.enable()
        assert hardware_server.service.state == proto.GROUP_STATE_DAMPED
        assert control.session_state is ControlState.UNCERTAIN
        with pytest.raises(InvalidSessionStateError):
            control.start(frame())
        control.damp()
        control.start(frame())


def test_control_rpc_error_preserves_status(hardware_server: RunningServer) -> None:
    hardware_server.service.enable_failure = grpc.StatusCode.FAILED_PRECONDITION
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest") as control,
        pytest.raises(ControlRequestError) as raised,
    ):
        control.enable()
    assert raised.value.code == "FAILED_PRECONDITION"
    assert raised.value.operation == "enable group"


def test_renewal_failure_is_reported(hardware_server: RunningServer) -> None:
    hardware_server.service.renew_failure = grpc.StatusCode.PERMISSION_DENIED
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest", lease_duration=0.04) as control,
    ):
        deadline = time.monotonic() + 1.0
        while control._renewal_error is None and time.monotonic() < deadline:
            time.sleep(0.005)
        assert hardware_server.service.renew_count >= 1
        with pytest.raises(LeaseLostError):
            control.recover()


def test_disable_can_retry_after_an_unconfirmed_reply(hardware_server: RunningServer) -> None:
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest") as control,
    ):
        control.enable()
        control.start(frame())
        hardware_server.service.disable_failure = grpc.StatusCode.UNAVAILABLE
        with pytest.raises(ControlRequestError) as failure:
            control.disable()
        assert failure.value.code == "UNAVAILABLE"
        assert_control_state(control.session_state, ControlState.UNCERTAIN)
        hardware_server.service.disable_failure = None
        control.disable()
        assert_control_state(control.session_state, ControlState.READY)


@pytest.mark.parametrize("code", [grpc.StatusCode.INTERNAL, grpc.StatusCode.FAILED_PRECONDITION])
def test_release_preserves_structured_errors(
    hardware_server: RunningServer, code: grpc.StatusCode
) -> None:
    with Robot.connect(hardware_server.endpoint) as robot:
        control = robot.group("leg").acquire_control("pytest")
        hardware_server.service.release_failure = code
        with pytest.raises(ControlRequestError) as raised:
            control.release()
        assert control.session_state is ControlState.CLOSED
    assert (raised.value.operation, raised.value.code) == ("release lease", code.name)


def test_body_error_is_not_masked_by_cleanup_failure(hardware_server: RunningServer) -> None:
    with Robot.connect(hardware_server.endpoint) as robot:
        control = robot.group("leg").acquire_control("pytest")
        hardware_server.service.release_failure = grpc.StatusCode.INTERNAL
        with (
            pytest.warns(RuntimeWarning, match="release lease"),
            pytest.raises(ValueError, match="body failed"),
            control,
        ):
            raise ValueError("body failed")


def test_session_can_start_after_damping(hardware_server: RunningServer) -> None:
    service = hardware_server.service
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest") as control,
    ):
        control.enable()
        control.start(frame())
        control.damp()
        assert_control_state(control.session_state, ControlState.DAMPED)
        with pytest.raises(InvalidSessionStateError):
            control.submit(frame(0.1))
        assert service.command_count == 1
        control.start(frame(0.1))
        assert_control_state(control.session_state, ControlState.RUNNING)
        assert service.start_targets[0].position == pytest.approx(0.1)
        assert service.enable_count == 1


def test_unopened_command_stream_leaves_drives_damped(
    hardware_server: RunningServer, monkeypatch: pytest.MonkeyPatch
) -> None:
    def fail_open(_: object) -> None:
        raise RuntimeError("cannot open stream")

    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group().acquire_control("pytest") as control,
    ):
        control.enable()
        monkeypatch.setattr(robot._stub, "StreamCommands", fail_open)
        with pytest.raises(RuntimeError, match="cannot open stream"):
            control.start(frame())
        assert control.session_state is ControlState.DAMPED
        assert hardware_server.service.lifecycle_calls == ["AcquireLease", "EnableGroup"]


@pytest.mark.parametrize("restarting", [False, True])
def test_lost_start_reply_rolls_back_to_damped(
    hardware_server: RunningServer,
    restarting: bool,
) -> None:
    service = hardware_server.service
    with (
        Robot.connect(hardware_server.endpoint) as robot,
        robot.group("leg").acquire_control("pytest") as control,
    ):
        control.enable()
        if restarting:
            control.start(frame())
            control.damp()
        call_count = len(service.lifecycle_calls)
        service.start_failure = grpc.StatusCode.UNAVAILABLE
        with pytest.raises(ControlRequestError):
            control.start(frame(0.1))
        assert control.session_state is ControlState.DAMPED
        assert service.state == proto.GROUP_STATE_DAMPED
        assert service.lifecycle_calls[call_count:] == ["StartControl", "StopControl"]
        service.start_failure = None
        control.start(frame(0.1))
        control.submit(frame()).result()

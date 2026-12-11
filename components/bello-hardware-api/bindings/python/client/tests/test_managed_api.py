from __future__ import annotations

import threading
from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
from typing import Any, cast

import grpc  # type: ignore[import-untyped]
import pytest
from bello_hardware_api import hardware_pb2 as proto
from bello_hardware_api import hardware_pb2_grpc as rpc

from bello_hardware import (
    ProtocolError,
    RequestError,
    Robot,
    StateUnavailableError,
    TelemetryEvent,
    TelemetryReconnected,
)

from .conftest import FakeHardware


class ManagedHardware(FakeHardware, rpc.MotorConfigurationServiceServicer):
    def __init__(self) -> None:
        super().__init__()
        self.telemetry_requests: list[proto.WatchTelemetryRequest] = []
        self.telemetry_replies: list[proto.WatchTelemetryResponse] | None = None
        self.disconnect_before_event = False
        self.idle_reconnect = False
        self.disconnect_code = grpc.StatusCode.UNAVAILABLE
        self.release_idle_stream = threading.Event()
        self.frame_requests: list[proto.WatchFramesRequest] = []
        self.read_started = threading.Event()
        self.read_cancelled = threading.Event()
        self.jpeg = b"\xff\xd8" + bytes(4 * 1024 * 1024) + b"\xff\xd9"
        self.phase = proto.MOTOR_CONFIGURATION_PHASE_UNSPECIFIED
        self.commit_count = 0

    def WatchTelemetry(
        self, request: proto.WatchTelemetryRequest, context: Any
    ) -> Iterator[proto.WatchTelemetryResponse]:
        self.telemetry_requests.append(request)
        if self.telemetry_replies is not None:
            yield from self.telemetry_replies
            return
        if self.disconnect_before_event and len(self.telemetry_requests) == 1:
            context.send_initial_metadata(())
            context.abort(grpc.StatusCode.UNAVAILABLE, "fixture disconnected before first event")
        if self.idle_reconnect:
            if len(self.telemetry_requests) == 2:
                context.abort(grpc.StatusCode.UNAVAILABLE, "subscription rejected")
            context.send_initial_metadata(())
            self.release_idle_stream.wait(timeout=5)
        yield proto.WatchTelemetryResponse(group=proto.GroupTelemetry(group_id=7))
        yield proto.WatchTelemetryResponse(
            monotonic_ns=10,
            motor=proto.MotorTelemetry(motor_id=self.inventory.motors[0].motor_id, position=0.25),
        )
        if len(self.telemetry_requests) == 1:
            context.abort(self.disconnect_code, "fixture disconnected")
        yield proto.WatchTelemetryResponse(
            monotonic_ns=11,
            health=proto.HealthTelemetry(component="grpc_telemetry", dropped_events=5),
        )

    def GetCameras(
        self, request: proto.GetCamerasRequest, context: Any
    ) -> proto.GetCamerasResponse:
        return proto.GetCamerasResponse(
            cameras=[proto.Camera(name="stereo", width=3200, height=1200, fps=30, source="mujoco")],
            local_sources={"stereo": proto.LocalCameraSource(unixfd_socket="/tmp/source")},
        )

    def WatchFrames(
        self, request: proto.WatchFramesRequest, context: Any
    ) -> Iterator[proto.WatchFramesResponse]:
        self.frame_requests.append(request)
        if request.name != "stereo":
            context.abort(grpc.StatusCode.NOT_FOUND, "unknown camera")
        yield proto.WatchFramesResponse(
            frame=proto.CameraFrame(
                name="stereo",
                jpeg=self.jpeg,
                sequence=7,
                capture_ns=100,
                received_ns=120,
                flags=2,
                simulation_time_ns=0,
            )
        )
        if not request.latest_only:
            context.abort(grpc.StatusCode.RESOURCE_EXHAUSTED, "camera consumer missed frames")
        context.add_callback(self.read_cancelled.set)
        self.read_started.set()
        self.read_cancelled.wait(timeout=5)

    def PrepareMotorConfiguration(
        self, request: proto.PrepareMotorConfigurationRequest, context: Any
    ) -> proto.PrepareMotorConfigurationResponse:
        assert request.kind == proto.MOTOR_CONFIGURATION_KIND_ZERO and request.motor == "hip_motor"
        self.phase = proto.MOTOR_CONFIGURATION_PHASE_READY
        return proto.PrepareMotorConfigurationResponse(id="operation-id")

    def CommitMotorConfiguration(
        self, request: proto.CommitMotorConfigurationRequest, context: Any
    ) -> proto.CommitMotorConfigurationResponse:
        assert request.id == "operation-id"
        self.commit_count += 1
        self.phase = proto.MOTOR_CONFIGURATION_PHASE_UNVERIFIED
        context.abort(grpc.StatusCode.UNAVAILABLE, "lost write reply")
        raise AssertionError("abort returned")

    def GetMotorConfiguration(
        self, request: proto.GetMotorConfigurationRequest, context: Any
    ) -> proto.GetMotorConfigurationResponse:
        return proto.GetMotorConfigurationResponse(
            id=request.id, motor="hip_motor", phase=self.phase
        )

    def CancelMotorConfiguration(
        self, request: proto.CancelMotorConfigurationRequest, context: Any
    ) -> proto.CancelMotorConfigurationResponse:
        assert request.id == "operation-id"
        self.phase = proto.MOTOR_CONFIGURATION_PHASE_CANCELLED
        return proto.CancelMotorConfigurationResponse()


@pytest.fixture
def managed_server() -> Iterator[tuple[str, ManagedHardware]]:
    with ThreadPoolExecutor(max_workers=4) as executor:
        server = grpc.server(executor)
        service = ManagedHardware()
        rpc.add_HardwareServiceServicer_to_server(service, server)  # type: ignore[no-untyped-call]
        rpc.add_MotorConfigurationServiceServicer_to_server(service, server)  # type: ignore[no-untyped-call]
        port = server.add_insecure_port("127.0.0.1:0")
        server.start()
        try:
            yield f"http://127.0.0.1:{port}", service
        finally:
            server.stop(grace=0).wait()


def test_one_shot_snapshot(managed_server: tuple[str, ManagedHardware]) -> None:
    endpoint, service = managed_server
    with Robot.connect(endpoint) as robot:
        frame = robot.state_frame(groups=(robot.group("leg"),), imus=("body",))
        assert {m.coordinate for m in frame.groups[0].motors} == {"hip", "knee"}
        assert service.state_frame_calls == 1
        assert not service.telemetry_requests


def test_filtered_stream_reports_gaps_and_resubscriptions(
    managed_server: tuple[str, ManagedHardware],
) -> None:
    endpoint, service = managed_server
    with (
        Robot.connect(endpoint) as robot,
        robot.watch_telemetry(kinds=("motor",), groups=("leg",), reconnect_delay=0.001) as events,
    ):
        motor = next(events)
        assert isinstance(motor, TelemetryEvent) and isinstance(motor.payload, proto.MotorTelemetry)
        assert (motor.monotonic_ns, motor.payload.position) == (10, 0.25)
        assert (motor.group, motor.motor_name) == ("leg", "hip_motor")
        service.inventory.motors[0].motor_id = 99
        service.inventory.motors[0].name = "replacement"
        service.inventory.inventory_fingerprint = b"j" * 32
        assert isinstance(next(events), TelemetryReconnected)
        remapped = next(events)
        assert isinstance(remapped, TelemetryEvent) and isinstance(
            remapped.payload, proto.MotorTelemetry
        )
        assert (remapped.payload.motor_id, remapped.group, remapped.motor_name) == (
            99,
            "leg",
            "replacement",
        )
        loss = next(events)
        assert isinstance(loss, TelemetryEvent) and isinstance(loss.payload, proto.HealthTelemetry)
        assert loss.payload.dropped_events == 5
        with pytest.raises(StopIteration):
            next(events)
        assert service.telemetry_requests == [
            proto.WatchTelemetryRequest(
                inventory_fingerprint=value, groups=["leg"], include_motors=True
            )
            for value in (b"i" * 32, b"j" * 32)
        ]


def test_command_policy_subscription_resolves_motor_and_group_names(
    managed_server: tuple[str, ManagedHardware],
) -> None:
    endpoint, service = managed_server
    policies = [
        proto.CommandPolicyTelemetry(
            motor_id=11,
            check=proto.COMMAND_POLICY_CHECK_LIMIT,
            behavior=proto.COMMAND_BEHAVIOR_CLAMP,
            detail="clamped position",
            command_modified=True,
        ),
        proto.CommandPolicyTelemetry(
            motor_id=12,
            check=proto.COMMAND_POLICY_CHECK_POSITION_STEP,
            behavior=proto.COMMAND_BEHAVIOR_REJECT,
            detail="position step exceeds limit",
            command_rejected=True,
        ),
        proto.CommandPolicyTelemetry(
            motor_id=11,
            check=proto.COMMAND_POLICY_CHECK_LIMIT,
            behavior=proto.COMMAND_BEHAVIOR_FAULT,
            detail="torque exceeds limit",
            command_rejected=True,
            fault_response=proto.FAULT_RESPONSE_DISABLE,
        ),
    ]
    service.telemetry_replies = [
        proto.WatchTelemetryResponse(group=proto.GroupTelemetry(group_id=7)),
        *(
            proto.WatchTelemetryResponse(monotonic_ns=i, command_policy=policy)
            for i, policy in enumerate(policies, start=10)
        ),
    ]
    with (
        Robot.connect(endpoint) as robot,
        robot.watch_telemetry(kinds=("command_policy",), groups=("leg",)) as events,
    ):
        assert list(events) == [
            TelemetryEvent(i, policy, "leg", "hip_motor" if policy.motor_id == 11 else "knee_motor")
            for i, policy in enumerate(policies, start=10)
        ]
    assert service.telemetry_requests == [
        proto.WatchTelemetryRequest(
            inventory_fingerprint=b"i" * 32, groups=["leg"], include_command_policy_events=True
        )
    ]


def test_stream_reconnects_before_first_payload(
    managed_server: tuple[str, ManagedHardware],
) -> None:
    endpoint, service = managed_server
    service.disconnect_before_event = True
    with (
        Robot.connect(endpoint) as robot,
        robot.watch_telemetry(kinds=("motor",), reconnect_delay=0.001) as events,
    ):
        assert isinstance(next(events), TelemetryReconnected)
        event = next(events)
        assert isinstance(event, TelemetryEvent) and isinstance(event.payload, proto.MotorTelemetry)
        assert event.payload.position == 0.25
        assert len(service.telemetry_requests) == 2


def test_idle_resubscription_reports_reconnected_at_headers(
    managed_server: tuple[str, ManagedHardware],
) -> None:
    endpoint, service = managed_server
    service.disconnect_before_event = True
    service.idle_reconnect = True
    with (
        Robot.connect(endpoint) as robot,
        robot.watch_telemetry(kinds=("motor",), reconnect_delay=0.001) as events,
        ThreadPoolExecutor(max_workers=1) as executor,
    ):
        waiting = executor.submit(next, events)
        try:
            assert isinstance(waiting.result(timeout=2), TelemetryReconnected)
            assert len(service.telemetry_requests) == 3
        finally:
            service.release_idle_stream.set()
        event = next(events)
        assert isinstance(event, TelemetryEvent) and isinstance(event.payload, proto.MotorTelemetry)


def test_stream_without_reconnect_surfaces_error(
    managed_server: tuple[str, ManagedHardware],
) -> None:
    endpoint, service = managed_server
    with Robot.connect(endpoint) as robot:
        events = robot.watch_telemetry(kinds=("motor",), reconnect_delay=None)
        next(events)
        with pytest.raises(RequestError) as failure:
            next(events)
        assert failure.value.code == "UNAVAILABLE"
        assert len(service.telemetry_requests) == 1


def test_latest_state_starts_partial_and_keeps_the_newest_value_per_device(
    managed_server: tuple[str, ManagedHardware],
) -> None:
    endpoint, service = managed_server
    service.inventory.power_boards.add(name="aux", serial_device="body_serial")
    group = TelemetryEvent(5, proto.GroupTelemetry(group_id=7), "leg")
    first_hip = TelemetryEvent(
        10, proto.MotorTelemetry(motor_id=11, position=0.25), "leg", "hip_motor"
    )
    imu = TelemetryEvent(11, proto.ImuTelemetry(imu_name="body", sample_age_ms=4))
    health = TelemetryEvent(12, proto.HealthTelemetry(component="can/main"))
    power = TelemetryEvent(13, proto.PowerBoardTelemetry(board_name="aux"))
    limit = TelemetryEvent(
        14,
        proto.CommandPolicyTelemetry(motor_id=12, check=proto.COMMAND_POLICY_CHECK_LIMIT),
        "leg",
        "knee_motor",
    )
    future_checks = [
        TelemetryEvent(
            t,
            proto.CommandPolicyTelemetry(motor_id=12, check=cast(proto.CommandPolicyCheck, check)),
            "leg",
            "knee_motor",
        )
        for t, check in ((15, 900), (16, 901))
    ]
    hip = TelemetryEvent(17, proto.MotorTelemetry(motor_id=11, position=0.5), "leg", "hip_motor")
    sent = [
        ("group", group),
        ("motor", first_hip),
        ("imu", imu),
        ("health", health),
        ("power_board", power),
        ("command_policy", limit),
        *(("command_policy", event) for event in future_checks),
        ("motor", hip),
    ]
    service.telemetry_replies = []
    for field, event in sent:
        reply = proto.WatchTelemetryResponse(monotonic_ns=event.monotonic_ns)
        getattr(reply, field).CopyFrom(event.payload)
        service.telemetry_replies.append(reply)
    with Robot.connect(endpoint) as robot, robot.watch_latest_state() as states:
        assert (states.latest.generation, states.latest.monotonic_ns) == (0, 0)
        assert states.latest.last_change is None

        state = states.changed()
        assert state is not None and state is states.latest
        assert (state.group("leg"), state.last_change, state.monotonic_ns) == (group, group, 5)
        assert state.health("can/main") is None
        assert state.motors == ()
        for lookup, name in (
            (state.motor, "hip_motor"),
            (state.coordinate, "hip"),
            (state.imu, "body"),
        ):
            with pytest.raises(StateUnavailableError):
                lookup(name)

        state = states.changed()
        assert state is not None
        assert state.motor("hip_motor") == state.coordinate("hip") == first_hip
        for _ in sent[2:]:
            state = states.changed()
        assert state is not None
        assert state.motor("hip_motor") == state.coordinate("hip") == hip
        assert (state.last_change, state.monotonic_ns, state.generation) == (hip, 17, 0)
        assert state.motors == (hip,)
        assert state.groups == (group,)
        assert (state.imu("body"), state.health("can/main")) == (imu, health)
        assert (state.imus, state.health_snapshots, state.power_boards) == (
            (imu,),
            (health,),
            (power,),
        )
        assert state.command_policies == (future_checks[-1], limit)
        with pytest.raises(StateUnavailableError):
            state.motor("unknown")
        assert states.changed() is None


@pytest.mark.parametrize(
    "code",
    [
        grpc.StatusCode.UNAVAILABLE,
        grpc.StatusCode.CANCELLED,
        grpc.StatusCode.DEADLINE_EXCEEDED,
        grpc.StatusCode.UNKNOWN,
    ],
)
def test_latest_state_clears_and_advances_generation_on_reconnect(
    managed_server: tuple[str, ManagedHardware], code: grpc.StatusCode
) -> None:
    endpoint, service = managed_server
    service.disconnect_code = code
    with (
        Robot.connect(endpoint) as robot,
        robot.watch_latest_state(reconnect_delay=0.001) as states,
    ):
        states.changed()
        state = states.changed()
        assert state is not None and state.coordinate("hip").payload.position == 0.25
        service.inventory.motors[0].motor_id = 99
        service.inventory.motors[0].name = "replacement"
        service.inventory.inventory_fingerprint = b"j" * 32

        state = states.changed()
        assert state is not None
        assert (state.generation, state.monotonic_ns) == (1, 0)
        assert state.last_change == TelemetryEvent(0, proto.GroupTelemetry(group_id=7), "leg")
        assert state.inventory.fingerprint == b"j" * 32
        with pytest.raises(StateUnavailableError):
            state.coordinate("hip")

        state = states.changed()
        assert state is not None
        assert state.coordinate("hip") == TelemetryEvent(
            10, proto.MotorTelemetry(motor_id=99, position=0.25), "leg", "replacement"
        )
        state = states.changed()
        assert state is not None
        assert state.health("grpc_telemetry") == TelemetryEvent(
            11, proto.HealthTelemetry(component="grpc_telemetry", dropped_events=5)
        )
        assert states.changed() is None
        assert states.latest.generation == 1


@pytest.mark.parametrize(
    "samples",
    [
        [proto.PowerBoardSample(tick_count=1), proto.PowerBoardSample(tick_count=2)],
        [proto.PowerBoardSample(sequence=256, tick_count=1)],
    ],
)
def test_latest_state_rejects_invalid_power_samples(
    managed_server: tuple[str, ManagedHardware], samples: list[proto.PowerBoardSample]
) -> None:
    endpoint, service = managed_server
    service.telemetry_replies = [
        proto.WatchTelemetryResponse(
            power_board=proto.PowerBoardTelemetry(board_name="aux", samples=samples)
        )
    ]
    with (
        Robot.connect(endpoint) as robot,
        robot.watch_latest_state() as states,
        pytest.raises(ProtocolError),
    ):
        states.changed()


@pytest.mark.parametrize(
    ("code", "reconnects"),
    [
        (grpc.StatusCode.UNAVAILABLE, True),
        (grpc.StatusCode.CANCELLED, True),
        (grpc.StatusCode.DEADLINE_EXCEEDED, True),
        (grpc.StatusCode.UNKNOWN, True),
        (grpc.StatusCode.INTERNAL, False),
    ],
)
def test_watch_telemetry_reconnects_only_on_transient_codes(
    managed_server: tuple[str, ManagedHardware], code: grpc.StatusCode, reconnects: bool
) -> None:
    endpoint, service = managed_server
    service.disconnect_code = code
    with Robot.connect(endpoint) as robot, robot.watch_telemetry(reconnect_delay=0.001) as events:
        next(events)
        next(events)
        if reconnects:
            assert isinstance(next(events), TelemetryReconnected)
        else:
            with pytest.raises(RequestError) as failure:
                next(events)
            assert failure.value.code == code.name


def test_latest_state_timeout_keeps_the_pending_read(
    managed_server: tuple[str, ManagedHardware],
) -> None:
    endpoint, service = managed_server
    service.idle_reconnect = True
    try:
        with Robot.connect(endpoint) as robot, robot.watch_latest_state() as states:
            with pytest.raises(ValueError):
                states.changed(timeout=0)
            with pytest.raises(TimeoutError):
                states.changed(timeout=0.05)
            service.release_idle_stream.set()
            state = states.changed(timeout=2)
            assert state is not None
            assert state.last_change == TelemetryEvent(0, proto.GroupTelemetry(group_id=7), "leg")
    finally:
        service.release_idle_stream.set()


def test_closing_latest_state_interrupts_a_pending_read(
    managed_server: tuple[str, ManagedHardware],
) -> None:
    endpoint, service = managed_server
    service.idle_reconnect = True
    try:
        with Robot.connect(endpoint) as robot:
            with robot.watch_latest_state() as states, pytest.raises(TimeoutError):
                states.changed(timeout=0.05)
            assert states.changed(timeout=1) is None
    finally:
        service.release_idle_stream.set()


def test_ordered_camera_keeps_large_frames_and_reports_loss(
    managed_server: tuple[str, ManagedHardware],
) -> None:
    endpoint, service = managed_server
    with Robot.connect(endpoint) as robot:
        catalog = robot.cameras()
        assert [(c.name, c.width, c.height) for c in catalog.cameras] == [("stereo", 3200, 1200)]
        assert catalog.local_sources["stereo"].unixfd_socket == "/tmp/source"
        with robot.watch_frames("stereo", mode="ordered") as frames:
            frame = next(frames)
            assert frame.jpeg == service.jpeg
            assert (frame.sequence, frame.capture_ns, frame.received_ns, frame.flags) == (
                7,
                100,
                120,
                2,
            )
            assert frame.HasField("simulation_time_ns") and frame.simulation_time_ns == 0
            with pytest.raises(RequestError) as failure:
                next(frames)
            assert failure.value.code == "RESOURCE_EXHAUSTED"
        assert not service.frame_requests[0].latest_only


def test_robot_close_cancels_blocked_camera_read(
    managed_server: tuple[str, ManagedHardware],
) -> None:
    endpoint, service = managed_server
    with Robot.connect(endpoint) as robot:
        frames = robot.watch_frames("stereo")
        next(frames)
        assert service.read_started.wait(timeout=2)
        assert service.frame_requests[0].latest_only
        with ThreadPoolExecutor(max_workers=1) as executor:
            blocked = executor.submit(next, frames, None)
            robot.close()
            assert blocked.result(timeout=2) is None
        assert service.read_cancelled.wait(timeout=2)


def test_maintenance_status_survives_lost_commit_reply(
    managed_server: tuple[str, ManagedHardware],
) -> None:
    endpoint, service = managed_server
    with Robot.connect(endpoint) as first:
        operation = first.maintenance.prepare("hip_motor", "zero")
        assert first.maintenance.status(operation).phase == proto.MOTOR_CONFIGURATION_PHASE_READY
        with pytest.raises(RequestError) as failure:
            first.maintenance.commit(operation)
        assert failure.value.code == "UNAVAILABLE"
    with Robot.connect(endpoint) as second:
        assert (
            second.maintenance.status(operation).phase == proto.MOTOR_CONFIGURATION_PHASE_UNVERIFIED
        )
        assert service.commit_count == 1
        another = second.maintenance.prepare("hip_motor", "zero")
        second.maintenance.cancel(another)
        assert second.maintenance.status(another).phase == proto.MOTOR_CONFIGURATION_PHASE_CANCELLED

from __future__ import annotations

import math
import threading
from abc import abstractmethod
from collections.abc import Callable, Collection, Iterator
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, Literal, TypeVar

import grpc  # type: ignore[import-untyped]
from bello_hardware_api import hardware_pb2 as proto

from .errors import ProtocolError, RequestError, rpc_error
from .power import _validate_board

if TYPE_CHECKING:
    from .robot import Robot

_Item = TypeVar("_Item")
TelemetryKind = Literal["motor", "group", "imu", "health", "command_policy", "power_board"]
ALL_TELEMETRY: tuple[TelemetryKind, ...] = (
    "motor",
    "group",
    "imu",
    "health",
    "command_policy",
    "power_board",
)
TelemetryPayload = (
    proto.MotorTelemetry
    | proto.GroupTelemetry
    | proto.ImuTelemetry
    | proto.HealthTelemetry
    | proto.CommandPolicyTelemetry
    | proto.PowerBoardTelemetry
)
FrameMode = Literal["latest", "ordered"]


@dataclass(frozen=True, slots=True)
class TelemetryEvent:
    """One timestamped daemon event. Health payloads can report lost events."""

    monotonic_ns: int
    payload: TelemetryPayload
    group: str | None = None
    motor_name: str | None = None


@dataclass(frozen=True, slots=True)
class TelemetryReconnected:
    """The subscription resumed. Events during the disconnect can be missing."""


class Subscription(Iterator[_Item]):
    """Single-reader subscription. close() also interrupts a pending read."""

    def __init__(self, robot: Robot, operation: str, subscribe: Callable[[], Any]) -> None:
        self._robot = robot
        self._operation = operation
        self._subscribe = subscribe
        self._closed = threading.Event()
        self._lock = threading.Lock()
        robot._begin_child()
        try:
            self._call = subscribe()
            self._items = self._read()
        except BaseException:
            robot._finish_child(None)
            raise
        robot._finish_child(self.close)

    @abstractmethod
    def _read(self) -> Iterator[_Item]: ...

    def __next__(self) -> _Item:
        if self._closed.is_set():
            raise StopIteration
        try:
            return next(self._items)
        except grpc.RpcError as error:
            closed = self._closed.is_set()
            self.close()
            if closed:
                raise StopIteration from None
            raise rpc_error(self._operation, error) from error
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        with self._lock:
            if self._closed.is_set():
                return
            self._closed.set()
            self._call.cancel()
        self._robot._unregister(self.close)

    def __enter__(self) -> Subscription[_Item]:
        return self

    def __exit__(self, exc_type: object, exc: object, traceback: object) -> None:
        self.close()


class FrameStream(Subscription[proto.CameraFrame]):
    def __init__(self, robot: Robot, name: str, mode: FrameMode) -> None:
        if mode not in ("latest", "ordered"):
            raise ValueError("frame mode must be 'latest' or 'ordered'")
        self._name = name
        request = proto.WatchFramesRequest(name=name, latest_only=mode == "latest")
        super().__init__(robot, "watch frames", lambda: robot._stub.WatchFrames(request))

    def _read(self) -> Iterator[proto.CameraFrame]:
        for reply in self._call:
            if not reply.HasField("frame") or reply.frame.name != self._name:
                raise ProtocolError(f"missing or mismatched frame for camera {self._name!r}")
            yield reply.frame


class TelemetryStream(Subscription[TelemetryEvent | TelemetryReconnected]):
    def __init__(
        self,
        robot: Robot,
        kinds: Collection[TelemetryKind],
        groups: tuple[str, ...],
        imus: tuple[str, ...],
        power_boards: tuple[str, ...],
        reconnect: bool,
        reconnect_delay: float,
        retryable: frozenset[str] = frozenset({"UNAVAILABLE"}),
    ) -> None:
        self._retryable = retryable
        self._kinds = frozenset(kinds)
        if unknown := self._kinds.difference(ALL_TELEMETRY):
            raise ValueError(f"unknown telemetry kinds: {sorted(unknown)}")
        if reconnect and (not math.isfinite(reconnect_delay) or reconnect_delay <= 0):
            raise ValueError("telemetry reconnect delay must be positive and finite")
        self._reconnect = reconnect
        self._delay = reconnect_delay
        request = proto.WatchTelemetryRequest(
            groups=groups,
            imus=imus,
            power_boards=power_boards,
            include_motors="motor" in kinds,
            include_imu="imu" in kinds,
            include_health="health" in kinds,
            include_power_boards="power_board" in kinds,
            include_command_policy_events="command_policy" in kinds,
        )
        self._inventory = robot.inventory

        def subscribe() -> Any:
            request.inventory_fingerprint = self._inventory.fingerprint
            return robot._stub.WatchTelemetry(request)

        super().__init__(robot, "watch telemetry", subscribe)

    def _read(self) -> Iterator[TelemetryEvent | TelemetryReconnected]:
        while not self._closed.is_set():
            try:
                for reply in self._call:
                    kind = reply.WhichOneof("payload")
                    if kind is None:
                        raise ProtocolError("telemetry event is missing its payload")
                    lagged = kind == "health" and reply.health.dropped_events > 0
                    if kind in self._kinds or lagged:
                        group = motor_name = None
                        if kind in ("motor", "command_policy"):
                            motor_id = getattr(reply, kind).motor_id
                            motor = self._inventory._motor_ids.get(motor_id)
                            if motor is None:
                                raise ProtocolError(f"unknown telemetry motor ID {motor_id}")
                            group, motor_name = motor.group, motor.name
                        elif kind == "group":
                            layout = self._inventory._group_ids.get(reply.group.group_id)
                            if layout is None:
                                raise ProtocolError(
                                    f"unknown telemetry group ID {reply.group.group_id}"
                                )
                            group = layout.name
                        elif kind == "power_board":
                            _validate_board(reply.power_board)
                        yield TelemetryEvent(
                            reply.monotonic_ns, getattr(reply, kind), group, motor_name
                        )
                return
            except grpc.RpcError as error:
                if not self._reconnect or error.code().name not in self._retryable:
                    raise
            while not self._closed.wait(self._delay):
                try:
                    self._inventory = self._robot.refresh_inventory()
                    break
                except RequestError as error:
                    if error.code not in self._retryable:
                        raise
            else:
                return
            with self._lock:
                if self._closed.is_set():
                    return
                self._call = self._subscribe()
            self._call.initial_metadata()
            if not self._closed.is_set() and (
                self._call.is_active() or self._call.code() == grpc.StatusCode.OK
            ):
                yield TelemetryReconnected()

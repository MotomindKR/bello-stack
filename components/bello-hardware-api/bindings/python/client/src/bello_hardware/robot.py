from __future__ import annotations

import threading
import warnings
from collections.abc import Callable, Sequence
from contextlib import suppress
from typing import Any, Literal

import grpc  # type: ignore[import-untyped]
from bello_hardware_api import hardware_pb2 as proto
from bello_hardware_api import hardware_pb2_grpc

from ._channel import create_channel
from ._inventory import Inventory, MotorGroup
from .errors import BelloError, RobotCleanupError, rpc_error
from .frames import _read_state_frame
from .maintenance import MotorMaintenance
from .power import PowerBoardSnapshot, _read_power
from .state import RobotStates
from .streams import ALL_TELEMETRY, FrameMode, FrameStream, TelemetryKind, TelemetryStream
from .tls import TlsCredentials
from .types import HandSample, HandState, HardwareStateFrame


class Robot:
    """Connected robot with a cached hardware inventory."""

    def __init__(self) -> None:
        raise TypeError("use Robot.connect() to connect to the hardware daemon")

    def _initialize_connection(self, channel: object, *, rpc_timeout: float) -> None:
        self._channel: Any = channel
        self._stub = hardware_pb2_grpc.HardwareServiceStub(  # type: ignore[no-untyped-call]
            channel
        )
        self._maintenance = MotorMaintenance(self)
        self._rpc_timeout = rpc_timeout
        self._child_cleanups: set[Callable[[], None]] = set()
        self._lifecycle = threading.Condition()
        self._state = "open"
        self._pending_children = 0
        self._close_error: RobotCleanupError | None = None
        self._inventory = self._fetch_inventory()

    @classmethod
    def connect(
        cls,
        endpoint: str = "http://127.0.0.1:50051",
        *,
        timeout: float = 5.0,
        tls: TlsCredentials | None = None,
    ) -> Robot:
        channel = create_channel(endpoint, timeout=timeout, tls=tls)
        try:
            robot = cls.__new__(cls)
            robot._initialize_connection(channel, rpc_timeout=timeout)
            return robot
        except BaseException:
            channel.close()
            raise

    @property
    def inventory(self) -> Inventory:
        """Return the current cached hardware inventory."""
        return self._inventory

    def refresh_inventory(self) -> Inventory:
        """Fetch and cache a fresh inventory on this connection."""
        with self._lifecycle:
            self._ensure_open()
            self._inventory = self._fetch_inventory()
            return self._inventory

    def _fetch_inventory(self) -> Inventory:
        return Inventory(
            self._unary("list hardware", self._stub.ListHardware, proto.ListHardwareRequest()),
            self,
        )

    def group(self, name: str | None = None) -> MotorGroup:
        inventory = self.inventory
        if name is None:
            names = inventory.group_names
            if len(names) != 1:
                raise ValueError(f"select one of the configured groups: {names}")
            name = names[0]
        if name not in inventory._groups:
            raise KeyError(f"unknown motor group {name!r}")
        return inventory._groups[name]

    def state_frame(
        self,
        *,
        groups: Sequence[MotorGroup] = (),
        imus: Sequence[str] | None = None,
        timeout: float | None = None,
    ) -> HardwareStateFrame:
        """Read a complete frame. An empty group selection reads all groups.

        Pass imus=None for all IMUs or imus=() to skip IMUs.
        """
        self._ensure_open()
        return _read_state_frame(self, groups=groups, imus=imus, timeout=timeout)

    def watch_telemetry(
        self,
        *,
        kinds: tuple[TelemetryKind, ...] = ALL_TELEMETRY,
        groups: tuple[str, ...] = (),
        imus: tuple[str, ...] = (),
        power_boards: tuple[str, ...] = (),
        reconnect: bool = True,
        reconnect_delay: float = 0.2,
    ) -> TelemetryStream:
        """Subscribe to individual events. A resumed stream yields TelemetryReconnected."""
        return TelemetryStream(self, kinds, groups, imus, power_boards, reconnect, reconnect_delay)

    def watch_latest_state(
        self, *, reconnect: bool = True, reconnect_delay: float = 0.2
    ) -> RobotStates:
        """Follow the latest value per device. A reconnect clears the state."""
        return RobotStates(self, reconnect, reconnect_delay)

    def cameras(self) -> proto.GetCamerasResponse:
        """Discover the current cameras and any host-local JPEG sockets."""
        self._ensure_open()
        catalog: proto.GetCamerasResponse = self._unary(
            "get cameras", self._stub.GetCameras, proto.GetCamerasRequest()
        )
        return catalog

    def watch_frames(self, name: str, *, mode: FrameMode = "latest") -> FrameStream:
        """Stream original JPEG frames. Ordered subscribers receive an error if they lag."""
        return FrameStream(self, name, mode)

    @property
    def maintenance(self) -> MotorMaintenance:
        return self._maintenance

    def hand_state(self, name: str) -> HandState:
        """Read the latest position and fault samples, each absent until first received."""
        self._ensure_open()
        state = self._unary(
            "get hand state", self._stub.GetHandState, proto.GetHandStateRequest(name=name)
        )

        def sample(value: proto.HandSample) -> HandSample:
            return HandSample(value.values, value.received_monotonic_ns, value.stale)

        return HandState(
            sample(state.positions) if state.HasField("positions") else None,
            sample(state.faults) if state.HasField("faults") else None,
            state.captured_monotonic_ns,
        )

    def read_power(
        self, *, boards: tuple[str, ...] = (), timeout: float | None = None
    ) -> tuple[PowerBoardSnapshot, ...]:
        """Read board telemetry without changing control state or owning a UART.

        Each call opens a new stream and returns one snapshot per selected board. A board may
        have no samples yet.
        """
        self._ensure_open()
        return _read_power(self, boards, timeout)

    def close(self) -> None:
        with self._lifecycle:
            if self._state == "closed":
                if self._close_error is not None:
                    raise self._close_error
                return
            if self._state == "closing":
                self._lifecycle.wait_for(lambda: self._state == "closed")
                if self._close_error is not None:
                    raise self._close_error
                return
            self._state = "closing"
            self._lifecycle.wait_for(lambda: self._pending_children == 0)
            cleanups = tuple(self._child_cleanups)
        errors: list[BaseException] = []
        for cleanup in cleanups:
            try:
                cleanup()
            except BaseException as error:
                errors.append(error)
        try:
            self._channel.close()
        except BaseException as error:
            errors.append(error)
        close_error = RobotCleanupError(errors) if errors else None
        with self._lifecycle:
            self._close_error = close_error
            self._state = "closed"
            self._lifecycle.notify_all()
        if close_error is not None:
            raise close_error

    def __enter__(self) -> Robot:
        self._ensure_open()
        return self

    def __exit__(self, exc_type: object, exc: object, traceback: object) -> Literal[False]:
        try:
            self.close()
        except RobotCleanupError as cleanup:
            if exc is None:
                raise
            with suppress(Warning):
                warnings.warn(str(cleanup), RuntimeWarning, stacklevel=2)
        return False

    def _begin_child(self) -> None:
        with self._lifecycle:
            if self._state != "open":
                raise BelloError("robot connection is closing or closed")
            self._pending_children += 1

    def _finish_child(self, cleanup: Callable[[], None] | None) -> None:
        with self._lifecycle:
            if cleanup is not None:
                self._child_cleanups.add(cleanup)
            self._pending_children -= 1
            self._lifecycle.notify_all()

    def _unregister(self, cleanup: Callable[[], None]) -> None:
        with self._lifecycle:
            self._child_cleanups.discard(cleanup)

    def _unary(
        self,
        operation: str,
        method: Callable[..., Any],
        request: Any,
        *,
        timeout: float | None = None,
        error: Callable[[str, grpc.RpcError], BelloError] = rpc_error,
    ) -> Any:
        try:
            return method(request, timeout=self._rpc_timeout if timeout is None else timeout)
        except grpc.RpcError as failure:
            raise error(operation, failure) from failure

    def _ensure_open(self) -> None:
        with self._lifecycle:
            if self._state != "open":
                raise BelloError("robot connection is closing or closed")

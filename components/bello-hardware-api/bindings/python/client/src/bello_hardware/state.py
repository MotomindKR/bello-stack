from __future__ import annotations

import math
import threading
import time
from concurrent.futures import Future, wait
from typing import TYPE_CHECKING, TypeVar

from bello_hardware_api import hardware_pb2 as proto

from ._inventory import Inventory
from .errors import StateUnavailableError
from .streams import ALL_TELEMETRY, TelemetryEvent, TelemetryReconnected, TelemetryStream

if TYPE_CHECKING:
    from .robot import Robot

_Key = TypeVar("_Key", str, tuple[str, int])
_KNOWN_CHECKS = frozenset(proto.CommandPolicyCheck.values())
_UNKNOWN_CHECK = -1
_RETRYABLE = frozenset({"UNAVAILABLE", "CANCELLED", "DEADLINE_EXCEEDED", "UNKNOWN"})
_Read = Future[TelemetryEvent | TelemetryReconnected | None]


class RobotState:
    """Latest telemetry event per device. The view can be partial.

    Lookups raise StateUnavailableError until the device reports in the current generation.
    The stream updates this object in place on each changed() call.
    """

    def __init__(self, inventory: Inventory) -> None:
        self._reset(inventory, generation=0)

    def _reset(self, inventory: Inventory, *, generation: int) -> None:
        self._inventory = inventory
        self._generation = generation
        self._monotonic_ns = 0
        self._last_change: TelemetryEvent | None = None
        self._motors: dict[str, TelemetryEvent] = {}
        self._groups: dict[str, TelemetryEvent] = {}
        self._imus: dict[str, TelemetryEvent] = {}
        self._health: dict[str, TelemetryEvent] = {}
        self._power_boards: dict[str, TelemetryEvent] = {}
        self._command_policies: dict[tuple[str, int], TelemetryEvent] = {}

    def _apply(self, event: TelemetryEvent) -> None:
        match event:
            case TelemetryEvent(payload=proto.MotorTelemetry(), motor_name=str(motor)):
                self._motors[motor] = event
            case TelemetryEvent(payload=proto.GroupTelemetry(), group=str(group)):
                self._groups[group] = event
            case TelemetryEvent(payload=proto.ImuTelemetry(imu_name=imu)):
                self._imus[imu] = event
            case TelemetryEvent(payload=proto.HealthTelemetry(component=component)):
                self._health[component] = event
            case TelemetryEvent(payload=proto.PowerBoardTelemetry(board_name=board)):
                self._power_boards[board] = event
            case TelemetryEvent(
                payload=proto.CommandPolicyTelemetry(check=check), motor_name=str(motor)
            ):
                slot = check if check in _KNOWN_CHECKS else _UNKNOWN_CHECK
                self._command_policies[(motor, slot)] = event
        self._monotonic_ns = event.monotonic_ns
        self._last_change = event

    @property
    def inventory(self) -> Inventory:
        """Inventory that resolved the names in this generation."""
        return self._inventory

    @property
    def generation(self) -> int:
        """Count of reconnects. Each reconnect clears every cached value."""
        return self._generation

    @property
    def monotonic_ns(self) -> int:
        """Daemon timestamp of the latest applied event, or 0 before the first event."""
        return self._monotonic_ns

    @property
    def last_change(self) -> TelemetryEvent | None:
        """Event applied by the most recent changed() call in this generation."""
        return self._last_change

    def motor(self, name: str) -> TelemetryEvent:
        return _lookup(self._motors, "motor", name)

    def coordinate(self, name: str) -> TelemetryEvent:
        motor = self._inventory._coordinates.get(name)
        event = None if motor is None else self._motors.get(motor.name)
        if event is None:
            raise StateUnavailableError("coordinate", name)
        return event

    def group(self, name: str) -> TelemetryEvent:
        return _lookup(self._groups, "motor group", name)

    def imu(self, name: str) -> TelemetryEvent:
        return _lookup(self._imus, "IMU", name)

    def health(self, component: str) -> TelemetryEvent | None:
        return self._health.get(component)

    @property
    def motors(self) -> tuple[TelemetryEvent, ...]:
        return _ordered(self._motors)

    @property
    def groups(self) -> tuple[TelemetryEvent, ...]:
        return _ordered(self._groups)

    @property
    def imus(self) -> tuple[TelemetryEvent, ...]:
        return _ordered(self._imus)

    @property
    def health_snapshots(self) -> tuple[TelemetryEvent, ...]:
        return _ordered(self._health)

    @property
    def power_boards(self) -> tuple[TelemetryEvent, ...]:
        return _ordered(self._power_boards)

    @property
    def command_policies(self) -> tuple[TelemetryEvent, ...]:
        """Latest event per motor and policy check. Unknown checks share one slot per motor."""
        return _ordered(self._command_policies)


def _lookup(events: dict[str, TelemetryEvent], kind: str, name: str) -> TelemetryEvent:
    try:
        return events[name]
    except KeyError:
        raise StateUnavailableError(kind, name) from None


def _ordered(events: dict[_Key, TelemetryEvent]) -> tuple[TelemetryEvent, ...]:
    return tuple(events[key] for key in sorted(events))


class RobotStates:
    """Latest-value view over every telemetry kind. Single reader.

    close() also interrupts a pending changed().
    """

    def __init__(self, robot: Robot, reconnect: bool, reconnect_delay: float) -> None:
        self._telemetry = TelemetryStream(
            robot, ALL_TELEMETRY, (), (), (), reconnect, reconnect_delay, _RETRYABLE
        )
        self._state = RobotState(self._telemetry._inventory)
        self._pending: _Read | None = None

    @property
    def latest(self) -> RobotState:
        """State as of the most recent changed() call."""
        return self._state

    def changed(self, timeout: float | None = None) -> RobotState | None:
        """Apply the next event and return the state, or None after the stream ends.

        A reconnect clears the state and increments its generation before the next event.
        Raise TimeoutError if no event arrives within timeout seconds. The pending read
        carries over to the next call.
        """
        if timeout is not None and (not math.isfinite(timeout) or timeout <= 0):
            raise ValueError("state timeout must be positive and finite")
        deadline = None if timeout is None else time.monotonic() + timeout
        while (event := self._next(deadline)) is not None:
            if isinstance(event, TelemetryReconnected):
                generation = self._state.generation + 1
                self._state._reset(self._telemetry._inventory, generation=generation)
            else:
                self._state._apply(event)
                return self._state
        return None

    def _next(self, deadline: float | None) -> TelemetryEvent | TelemetryReconnected | None:
        if self._pending is None:
            if deadline is None:
                return next(self._telemetry, None)
            pending: _Read = Future()
            threading.Thread(target=self._read, args=(pending,), daemon=True).start()
            self._pending = pending
        remaining = None if deadline is None else max(0.0, deadline - time.monotonic())
        if not wait((self._pending,), remaining).done:
            raise TimeoutError("timed out waiting for robot state")
        pending, self._pending = self._pending, None
        return pending.result()

    def _read(self, pending: _Read) -> None:
        try:
            pending.set_result(next(self._telemetry, None))
        except BaseException as error:
            pending.set_exception(error)

    def close(self) -> None:
        self._telemetry.close()

    def __enter__(self) -> RobotStates:
        return self

    def __exit__(self, exc_type: object, exc: object, traceback: object) -> None:
        self.close()

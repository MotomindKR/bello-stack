"""Read-only power board snapshots; independent of motor/IMU state frames."""

from __future__ import annotations

import math
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

import grpc  # type: ignore[import-untyped]
from bello_hardware_api import hardware_pb2 as proto

from ._inventory import _status
from .errors import ProtocolError, rpc_error
from .types import DeviceStatus

if TYPE_CHECKING:
    from .robot import Robot


PowerReading = (
    proto.PowerBattery
    | proto.PowerGpi
    | proto.PowerIwc
    | proto.PowerLegacyFault
    | proto.PowerEnvironment
    | proto.PowerLocalRails
    | proto.PowerVoltageCurrent
    | proto.PowerEncoder
    | int
)


@dataclass(frozen=True, slots=True)
class PowerSample:
    kind: str
    sequence: int
    sample_age_ms: float
    stale: bool
    reading: PowerReading


@dataclass(frozen=True, slots=True)
class PowerBoardSnapshot:
    board_name: str
    connection_generation: int
    status: DeviceStatus | None
    samples: tuple[PowerSample, ...]
    invalid_frames: int
    unknown_frames: int
    received_monotonic: float
    stale_timeout_ms: int

    def age_ms(self, sample: PowerSample) -> float:
        return sample.sample_age_ms + (time.monotonic() - self.received_monotonic) * 1000

    def is_stale(self, sample: PowerSample) -> bool:
        return sample.stale or self.age_ms(sample) >= self.stale_timeout_ms


def _finite(*values: float) -> bool:
    return all(math.isfinite(v) for v in values)


def _rail(rail: proto.PowerVoltageCurrent) -> bool:
    return _finite(rail.voltage_v, rail.current_a)


def _flags(flags: proto.PowerFlags) -> bool:
    return len(flags.active_names) <= 32


def _parts(message: Any, names: tuple[str, ...], valid: Callable[[Any], bool]) -> bool:
    return all(message.HasField(name) and valid(getattr(message, name)) for name in names)


def _validate_sample(sample: proto.PowerBoardSample) -> str:
    kind: str | None = sample.WhichOneof("reading")
    reading: Any = getattr(sample, kind) if kind else None
    match kind:
        case "battery":
            soc_ok = not reading.HasField("soc_percent") or 0 <= reading.soc_percent <= 100
            valid = _finite(reading.voltage_v, reading.current_a) and soc_ok
        case "iwc":
            valid = _parts(reading, ("info", "warning", "critical"), _flags)
        case "legacy_fault":
            valid = _parts(reading, ("alarm", "fault"), _flags)
        case "environment":
            valid = _finite(reading.temperature_c, reading.pressure_pa)
        case "local_rails":
            valid = _parts(reading, ("rail_20v0", "rail_5v0", "rail_3v3"), _rail)
        case "motor_rail":
            valid = _rail(reading)
        case "encoder":
            valid = _finite(reading.left_rpm, reading.right_rpm)
        case _:
            valid = kind in ("gpi", "tick_count")
    if kind is None or not valid or sample.sequence > 255:
        raise ProtocolError("invalid power board telemetry")
    return kind


def _validate_board(board: proto.PowerBoardTelemetry) -> list[str]:
    kinds = [_validate_sample(sample) for sample in board.samples]
    if len(set(kinds)) != len(kinds):
        raise ProtocolError("duplicate power measurement")
    return kinds


class PowerBoardReader:
    """Fetch one snapshot per selected board. Each read opens a new stream.

    A board may have no samples yet.
    """

    def __init__(self, robot: Robot, boards: tuple[str, ...]) -> None:
        self._robot = robot
        inventory = robot.inventory
        self._fingerprint = inventory.fingerprint
        known = {b.name: b for b in inventory.power_boards}
        try:
            self._boards = {name: known[name] for name in boards} if boards else known
        except KeyError as error:
            raise ValueError(f"unknown power board {error}") from error

    def read(self, timeout: float | None = None) -> tuple[PowerBoardSnapshot, ...]:
        self._robot._ensure_open()
        timeout = self._robot._rpc_timeout if timeout is None else timeout
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("power telemetry timeout must be finite and positive")
        if not self._boards:
            return ()
        started = time.monotonic()
        stream = None
        results: dict[str, PowerBoardSnapshot] = {}
        try:
            stream = self._robot._stub.WatchTelemetry(
                proto.WatchTelemetryRequest(
                    inventory_fingerprint=self._fingerprint,
                    include_power_boards=True,
                    power_boards=tuple(self._boards),
                ),
                timeout=timeout,
            )
            for event in stream:
                if event.WhichOneof("payload") != "power_board":
                    continue
                b = event.power_board
                if b.board_name not in self._boards:
                    raise ProtocolError("unexpected power board")
                kinds = _validate_board(b)
                received = time.monotonic()
                # Conservatively include this request's complete elapsed time.
                elapsed_ms = (received - started) * 1000
                samples = tuple(
                    PowerSample(
                        kind, s.sequence, s.sample_age_ms + elapsed_ms, s.stale, getattr(s, kind)
                    )
                    for s, kind in zip(b.samples, kinds, strict=True)
                )
                results[b.board_name] = PowerBoardSnapshot(
                    b.board_name,
                    b.connection_generation,
                    _status(b),
                    samples,
                    b.invalid_frames,
                    b.unknown_frames,
                    received,
                    self._boards[b.board_name].stale_timeout_ms,
                )
                if results.keys() == self._boards.keys():
                    return tuple(results[n] for n in sorted(results))
        except grpc.RpcError as error:
            raise rpc_error("power board telemetry", error) from error
        finally:
            if stream is not None:
                stream.cancel()
        raise ProtocolError("power telemetry stream ended before all boards responded")

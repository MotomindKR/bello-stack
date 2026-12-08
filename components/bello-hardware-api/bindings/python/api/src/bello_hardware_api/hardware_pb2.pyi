# mypy: ignore-errors
from google.protobuf.internal import containers as _containers
from google.protobuf.internal import enum_type_wrapper as _enum_type_wrapper
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Iterable as _Iterable, Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class MotorConfigurationKind(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    MOTOR_CONFIGURATION_KIND_UNSPECIFIED: _ClassVar[MotorConfigurationKind]
    MOTOR_CONFIGURATION_KIND_ZERO: _ClassVar[MotorConfigurationKind]
    MOTOR_CONFIGURATION_KIND_FIRMWARE: _ClassVar[MotorConfigurationKind]

class MotorConfigurationPhase(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    MOTOR_CONFIGURATION_PHASE_UNSPECIFIED: _ClassVar[MotorConfigurationPhase]
    MOTOR_CONFIGURATION_PHASE_PREPARING: _ClassVar[MotorConfigurationPhase]
    MOTOR_CONFIGURATION_PHASE_READY: _ClassVar[MotorConfigurationPhase]
    MOTOR_CONFIGURATION_PHASE_WRITING: _ClassVar[MotorConfigurationPhase]
    MOTOR_CONFIGURATION_PHASE_SUCCEEDED: _ClassVar[MotorConfigurationPhase]
    MOTOR_CONFIGURATION_PHASE_CANCELLED: _ClassVar[MotorConfigurationPhase]
    MOTOR_CONFIGURATION_PHASE_FAILED: _ClassVar[MotorConfigurationPhase]
    MOTOR_CONFIGURATION_PHASE_UNVERIFIED: _ClassVar[MotorConfigurationPhase]

class DeviceState(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    DEVICE_STATE_UNSPECIFIED: _ClassVar[DeviceState]
    DEVICE_STATE_STARTING: _ClassVar[DeviceState]
    DEVICE_STATE_CONNECTING: _ClassVar[DeviceState]
    DEVICE_STATE_ONLINE: _ClassVar[DeviceState]
    DEVICE_STATE_DEGRADED: _ClassVar[DeviceState]
    DEVICE_STATE_RECONNECTING: _ClassVar[DeviceState]
    DEVICE_STATE_FAULT: _ClassVar[DeviceState]
    DEVICE_STATE_SHUTDOWN: _ClassVar[DeviceState]

class GroupState(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    GROUP_STATE_UNSPECIFIED: _ClassVar[GroupState]
    GROUP_STATE_IDLE: _ClassVar[GroupState]
    GROUP_STATE_RUNNING: _ClassVar[GroupState]
    GROUP_STATE_FAULT: _ClassVar[GroupState]
    GROUP_STATE_SHUTDOWN: _ClassVar[GroupState]
    GROUP_STATE_DAMPED: _ClassVar[GroupState]
    GROUP_STATE_CONFIGURING: _ClassVar[GroupState]

class CommandPolicyCheck(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    COMMAND_POLICY_CHECK_UNSPECIFIED: _ClassVar[CommandPolicyCheck]
    COMMAND_POLICY_CHECK_LIMIT: _ClassVar[CommandPolicyCheck]
    COMMAND_POLICY_CHECK_POSITION_STEP: _ClassVar[CommandPolicyCheck]

class CommandBehavior(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    COMMAND_BEHAVIOR_UNSPECIFIED: _ClassVar[CommandBehavior]
    COMMAND_BEHAVIOR_CLAMP: _ClassVar[CommandBehavior]
    COMMAND_BEHAVIOR_REJECT: _ClassVar[CommandBehavior]
    COMMAND_BEHAVIOR_FAULT: _ClassVar[CommandBehavior]
    COMMAND_BEHAVIOR_WARN: _ClassVar[CommandBehavior]

class FaultResponse(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    FAULT_RESPONSE_UNSPECIFIED: _ClassVar[FaultResponse]
    FAULT_RESPONSE_DAMPING: _ClassVar[FaultResponse]
    FAULT_RESPONSE_DISABLE: _ClassVar[FaultResponse]

class GroupCause(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    GROUP_CAUSE_UNSPECIFIED: _ClassVar[GroupCause]
    GROUP_CAUSE_ENABLE: _ClassVar[GroupCause]
    GROUP_CAUSE_START: _ClassVar[GroupCause]
    GROUP_CAUSE_STOP: _ClassVar[GroupCause]
    GROUP_CAUSE_COMMAND_TIMEOUT: _ClassVar[GroupCause]
    GROUP_CAUSE_DISABLE: _ClassVar[GroupCause]
    GROUP_CAUSE_RECOVER: _ClassVar[GroupCause]
    GROUP_CAUSE_COMMAND_LIMIT: _ClassVar[GroupCause]
    GROUP_CAUSE_COMMAND_POSITION_STEP: _ClassVar[GroupCause]
    GROUP_CAUSE_SAFE_POSITION: _ClassVar[GroupCause]
    GROUP_CAUSE_STALE_FEEDBACK: _ClassVar[GroupCause]
    GROUP_CAUSE_TEMPERATURE: _ClassVar[GroupCause]
    GROUP_CAUSE_REPORTED_MOTOR_FAULT: _ClassVar[GroupCause]
    GROUP_CAUSE_MODE_STATUS: _ClassVar[GroupCause]
    GROUP_CAUSE_COMMUNICATION: _ClassVar[GroupCause]
    GROUP_CAUSE_TRANSMISSION: _ClassVar[GroupCause]
    GROUP_CAUSE_LEASE_LOSS: _ClassVar[GroupCause]
    GROUP_CAUSE_EXIT: _ClassVar[GroupCause]
    GROUP_CAUSE_INTERNAL: _ClassVar[GroupCause]
    GROUP_CAUSE_CONFIGURATION: _ClassVar[GroupCause]

class CommandResult(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    COMMAND_RESULT_UNSPECIFIED: _ClassVar[CommandResult]
    COMMAND_RESULT_ACCEPTED: _ClassVar[CommandResult]
    COMMAND_RESULT_UNKNOWN_GROUP: _ClassVar[CommandResult]
    COMMAND_RESULT_LEASE_LOST: _ClassVar[CommandResult]
    COMMAND_RESULT_INVALID_STATE: _ClassVar[CommandResult]
    COMMAND_RESULT_INCOMPLETE_GROUP: _ClassVar[CommandResult]
    COMMAND_RESULT_STALE_SEQUENCE: _ClassVar[CommandResult]
    COMMAND_RESULT_UNSAFE: _ClassVar[CommandResult]
    COMMAND_RESULT_SUPERSEDED: _ClassVar[CommandResult]
    COMMAND_RESULT_CONTROLLER_STOPPED: _ClassVar[CommandResult]
    COMMAND_RESULT_EXPIRED: _ClassVar[CommandResult]

class CameraLayout(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    CAMERA_LAYOUT_UNSPECIFIED: _ClassVar[CameraLayout]
    CAMERA_LAYOUT_MONO: _ClassVar[CameraLayout]
    CAMERA_LAYOUT_STEREO_SIDE_BY_SIDE: _ClassVar[CameraLayout]

class HandMode(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    HAND_MODE_UNSPECIFIED: _ClassVar[HandMode]
    HAND_MODE_DISABLED: _ClassVar[HandMode]
    HAND_MODE_MONITOR: _ClassVar[HandMode]
    HAND_MODE_CONTROL: _ClassVar[HandMode]
MOTOR_CONFIGURATION_KIND_UNSPECIFIED: MotorConfigurationKind
MOTOR_CONFIGURATION_KIND_ZERO: MotorConfigurationKind
MOTOR_CONFIGURATION_KIND_FIRMWARE: MotorConfigurationKind
MOTOR_CONFIGURATION_PHASE_UNSPECIFIED: MotorConfigurationPhase
MOTOR_CONFIGURATION_PHASE_PREPARING: MotorConfigurationPhase
MOTOR_CONFIGURATION_PHASE_READY: MotorConfigurationPhase
MOTOR_CONFIGURATION_PHASE_WRITING: MotorConfigurationPhase
MOTOR_CONFIGURATION_PHASE_SUCCEEDED: MotorConfigurationPhase
MOTOR_CONFIGURATION_PHASE_CANCELLED: MotorConfigurationPhase
MOTOR_CONFIGURATION_PHASE_FAILED: MotorConfigurationPhase
MOTOR_CONFIGURATION_PHASE_UNVERIFIED: MotorConfigurationPhase
DEVICE_STATE_UNSPECIFIED: DeviceState
DEVICE_STATE_STARTING: DeviceState
DEVICE_STATE_CONNECTING: DeviceState
DEVICE_STATE_ONLINE: DeviceState
DEVICE_STATE_DEGRADED: DeviceState
DEVICE_STATE_RECONNECTING: DeviceState
DEVICE_STATE_FAULT: DeviceState
DEVICE_STATE_SHUTDOWN: DeviceState
GROUP_STATE_UNSPECIFIED: GroupState
GROUP_STATE_IDLE: GroupState
GROUP_STATE_RUNNING: GroupState
GROUP_STATE_FAULT: GroupState
GROUP_STATE_SHUTDOWN: GroupState
GROUP_STATE_DAMPED: GroupState
GROUP_STATE_CONFIGURING: GroupState
COMMAND_POLICY_CHECK_UNSPECIFIED: CommandPolicyCheck
COMMAND_POLICY_CHECK_LIMIT: CommandPolicyCheck
COMMAND_POLICY_CHECK_POSITION_STEP: CommandPolicyCheck
COMMAND_BEHAVIOR_UNSPECIFIED: CommandBehavior
COMMAND_BEHAVIOR_CLAMP: CommandBehavior
COMMAND_BEHAVIOR_REJECT: CommandBehavior
COMMAND_BEHAVIOR_FAULT: CommandBehavior
COMMAND_BEHAVIOR_WARN: CommandBehavior
FAULT_RESPONSE_UNSPECIFIED: FaultResponse
FAULT_RESPONSE_DAMPING: FaultResponse
FAULT_RESPONSE_DISABLE: FaultResponse
GROUP_CAUSE_UNSPECIFIED: GroupCause
GROUP_CAUSE_ENABLE: GroupCause
GROUP_CAUSE_START: GroupCause
GROUP_CAUSE_STOP: GroupCause
GROUP_CAUSE_COMMAND_TIMEOUT: GroupCause
GROUP_CAUSE_DISABLE: GroupCause
GROUP_CAUSE_RECOVER: GroupCause
GROUP_CAUSE_COMMAND_LIMIT: GroupCause
GROUP_CAUSE_COMMAND_POSITION_STEP: GroupCause
GROUP_CAUSE_SAFE_POSITION: GroupCause
GROUP_CAUSE_STALE_FEEDBACK: GroupCause
GROUP_CAUSE_TEMPERATURE: GroupCause
GROUP_CAUSE_REPORTED_MOTOR_FAULT: GroupCause
GROUP_CAUSE_MODE_STATUS: GroupCause
GROUP_CAUSE_COMMUNICATION: GroupCause
GROUP_CAUSE_TRANSMISSION: GroupCause
GROUP_CAUSE_LEASE_LOSS: GroupCause
GROUP_CAUSE_EXIT: GroupCause
GROUP_CAUSE_INTERNAL: GroupCause
GROUP_CAUSE_CONFIGURATION: GroupCause
COMMAND_RESULT_UNSPECIFIED: CommandResult
COMMAND_RESULT_ACCEPTED: CommandResult
COMMAND_RESULT_UNKNOWN_GROUP: CommandResult
COMMAND_RESULT_LEASE_LOST: CommandResult
COMMAND_RESULT_INVALID_STATE: CommandResult
COMMAND_RESULT_INCOMPLETE_GROUP: CommandResult
COMMAND_RESULT_STALE_SEQUENCE: CommandResult
COMMAND_RESULT_UNSAFE: CommandResult
COMMAND_RESULT_SUPERSEDED: CommandResult
COMMAND_RESULT_CONTROLLER_STOPPED: CommandResult
COMMAND_RESULT_EXPIRED: CommandResult
CAMERA_LAYOUT_UNSPECIFIED: CameraLayout
CAMERA_LAYOUT_MONO: CameraLayout
CAMERA_LAYOUT_STEREO_SIDE_BY_SIDE: CameraLayout
HAND_MODE_UNSPECIFIED: HandMode
HAND_MODE_DISABLED: HandMode
HAND_MODE_MONITOR: HandMode
HAND_MODE_CONTROL: HandMode

class PrepareMotorConfigurationRequest(_message.Message):
    __slots__ = ("motor", "kind")
    MOTOR_FIELD_NUMBER: _ClassVar[int]
    KIND_FIELD_NUMBER: _ClassVar[int]
    motor: str
    kind: MotorConfigurationKind
    def __init__(self, motor: _Optional[str] = ..., kind: _Optional[_Union[MotorConfigurationKind, str]] = ...) -> None: ...

class PrepareMotorConfigurationResponse(_message.Message):
    __slots__ = ("id",)
    ID_FIELD_NUMBER: _ClassVar[int]
    id: str
    def __init__(self, id: _Optional[str] = ...) -> None: ...

class CommitMotorConfigurationRequest(_message.Message):
    __slots__ = ("id",)
    ID_FIELD_NUMBER: _ClassVar[int]
    id: str
    def __init__(self, id: _Optional[str] = ...) -> None: ...

class CommitMotorConfigurationResponse(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class CancelMotorConfigurationRequest(_message.Message):
    __slots__ = ("id",)
    ID_FIELD_NUMBER: _ClassVar[int]
    id: str
    def __init__(self, id: _Optional[str] = ...) -> None: ...

class CancelMotorConfigurationResponse(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class GetMotorConfigurationRequest(_message.Message):
    __slots__ = ("id",)
    ID_FIELD_NUMBER: _ClassVar[int]
    id: str
    def __init__(self, id: _Optional[str] = ...) -> None: ...

class GetMotorConfigurationResponse(_message.Message):
    __slots__ = ("id", "motor", "kind", "phase", "motor_uuid", "current_version", "target_version", "progress_percent", "detail", "reviewed_position_rad")
    ID_FIELD_NUMBER: _ClassVar[int]
    MOTOR_FIELD_NUMBER: _ClassVar[int]
    KIND_FIELD_NUMBER: _ClassVar[int]
    PHASE_FIELD_NUMBER: _ClassVar[int]
    MOTOR_UUID_FIELD_NUMBER: _ClassVar[int]
    CURRENT_VERSION_FIELD_NUMBER: _ClassVar[int]
    TARGET_VERSION_FIELD_NUMBER: _ClassVar[int]
    PROGRESS_PERCENT_FIELD_NUMBER: _ClassVar[int]
    DETAIL_FIELD_NUMBER: _ClassVar[int]
    REVIEWED_POSITION_RAD_FIELD_NUMBER: _ClassVar[int]
    id: str
    motor: str
    kind: MotorConfigurationKind
    phase: MotorConfigurationPhase
    motor_uuid: bytes
    current_version: str
    target_version: str
    progress_percent: int
    detail: str
    reviewed_position_rad: float
    def __init__(self, id: _Optional[str] = ..., motor: _Optional[str] = ..., kind: _Optional[_Union[MotorConfigurationKind, str]] = ..., phase: _Optional[_Union[MotorConfigurationPhase, str]] = ..., motor_uuid: _Optional[bytes] = ..., current_version: _Optional[str] = ..., target_version: _Optional[str] = ..., progress_percent: _Optional[int] = ..., detail: _Optional[str] = ..., reviewed_position_rad: _Optional[float] = ...) -> None: ...

class DeviceStatus(_message.Message):
    __slots__ = ("state", "detail", "transition_count")
    STATE_FIELD_NUMBER: _ClassVar[int]
    DETAIL_FIELD_NUMBER: _ClassVar[int]
    TRANSITION_COUNT_FIELD_NUMBER: _ClassVar[int]
    state: DeviceState
    detail: str
    transition_count: int
    def __init__(self, state: _Optional[_Union[DeviceState, str]] = ..., detail: _Optional[str] = ..., transition_count: _Optional[int] = ...) -> None: ...

class MotorAddress(_message.Message):
    __slots__ = ("bus", "id")
    BUS_FIELD_NUMBER: _ClassVar[int]
    ID_FIELD_NUMBER: _ClassVar[int]
    bus: str
    id: int
    def __init__(self, bus: _Optional[str] = ..., id: _Optional[int] = ...) -> None: ...

class BusInfo(_message.Message):
    __slots__ = ("name", "transport", "host_id", "status")
    NAME_FIELD_NUMBER: _ClassVar[int]
    TRANSPORT_FIELD_NUMBER: _ClassVar[int]
    HOST_ID_FIELD_NUMBER: _ClassVar[int]
    STATUS_FIELD_NUMBER: _ClassVar[int]
    name: str
    transport: str
    host_id: int
    status: DeviceStatus
    def __init__(self, name: _Optional[str] = ..., transport: _Optional[str] = ..., host_id: _Optional[int] = ..., status: _Optional[_Union[DeviceStatus, _Mapping]] = ...) -> None: ...

class SerialDeviceInfo(_message.Message):
    __slots__ = ("name", "port", "baud_rate", "status")
    NAME_FIELD_NUMBER: _ClassVar[int]
    PORT_FIELD_NUMBER: _ClassVar[int]
    BAUD_RATE_FIELD_NUMBER: _ClassVar[int]
    STATUS_FIELD_NUMBER: _ClassVar[int]
    name: str
    port: str
    baud_rate: int
    status: DeviceStatus
    def __init__(self, name: _Optional[str] = ..., port: _Optional[str] = ..., baud_rate: _Optional[int] = ..., status: _Optional[_Union[DeviceStatus, _Mapping]] = ...) -> None: ...

class ImuInfo(_message.Message):
    __slots__ = ("name", "serial_device", "status", "source_frame", "output_frame")
    NAME_FIELD_NUMBER: _ClassVar[int]
    SERIAL_DEVICE_FIELD_NUMBER: _ClassVar[int]
    STATUS_FIELD_NUMBER: _ClassVar[int]
    SOURCE_FRAME_FIELD_NUMBER: _ClassVar[int]
    OUTPUT_FRAME_FIELD_NUMBER: _ClassVar[int]
    name: str
    serial_device: str
    status: DeviceStatus
    source_frame: str
    output_frame: str
    def __init__(self, name: _Optional[str] = ..., serial_device: _Optional[str] = ..., status: _Optional[_Union[DeviceStatus, _Mapping]] = ..., source_frame: _Optional[str] = ..., output_frame: _Optional[str] = ...) -> None: ...

class MotorLimits(_message.Message):
    __slots__ = ("position_min", "position_max", "velocity_min", "velocity_max", "torque_min", "torque_max", "kp_min", "kp_max", "kd_min", "kd_max")
    POSITION_MIN_FIELD_NUMBER: _ClassVar[int]
    POSITION_MAX_FIELD_NUMBER: _ClassVar[int]
    VELOCITY_MIN_FIELD_NUMBER: _ClassVar[int]
    VELOCITY_MAX_FIELD_NUMBER: _ClassVar[int]
    TORQUE_MIN_FIELD_NUMBER: _ClassVar[int]
    TORQUE_MAX_FIELD_NUMBER: _ClassVar[int]
    KP_MIN_FIELD_NUMBER: _ClassVar[int]
    KP_MAX_FIELD_NUMBER: _ClassVar[int]
    KD_MIN_FIELD_NUMBER: _ClassVar[int]
    KD_MAX_FIELD_NUMBER: _ClassVar[int]
    position_min: float
    position_max: float
    velocity_min: float
    velocity_max: float
    torque_min: float
    torque_max: float
    kp_min: float
    kp_max: float
    kd_min: float
    kd_max: float
    def __init__(self, position_min: _Optional[float] = ..., position_max: _Optional[float] = ..., velocity_min: _Optional[float] = ..., velocity_max: _Optional[float] = ..., torque_min: _Optional[float] = ..., torque_max: _Optional[float] = ..., kp_min: _Optional[float] = ..., kp_max: _Optional[float] = ..., kd_min: _Optional[float] = ..., kd_max: _Optional[float] = ...) -> None: ...

class MotorInfo(_message.Message):
    __slots__ = ("name", "coordinate", "group", "address", "model", "direction", "status", "limits", "firmware_version")
    NAME_FIELD_NUMBER: _ClassVar[int]
    COORDINATE_FIELD_NUMBER: _ClassVar[int]
    GROUP_FIELD_NUMBER: _ClassVar[int]
    ADDRESS_FIELD_NUMBER: _ClassVar[int]
    MODEL_FIELD_NUMBER: _ClassVar[int]
    DIRECTION_FIELD_NUMBER: _ClassVar[int]
    STATUS_FIELD_NUMBER: _ClassVar[int]
    LIMITS_FIELD_NUMBER: _ClassVar[int]
    FIRMWARE_VERSION_FIELD_NUMBER: _ClassVar[int]
    name: str
    coordinate: str
    group: str
    address: MotorAddress
    model: str
    direction: int
    status: DeviceStatus
    limits: MotorLimits
    firmware_version: str
    def __init__(self, name: _Optional[str] = ..., coordinate: _Optional[str] = ..., group: _Optional[str] = ..., address: _Optional[_Union[MotorAddress, _Mapping]] = ..., model: _Optional[str] = ..., direction: _Optional[int] = ..., status: _Optional[_Union[DeviceStatus, _Mapping]] = ..., limits: _Optional[_Union[MotorLimits, _Mapping]] = ..., firmware_version: _Optional[str] = ...) -> None: ...

class GroupInfo(_message.Message):
    __slots__ = ("name", "control_rate_hz", "state", "motors", "commandable_joints")
    NAME_FIELD_NUMBER: _ClassVar[int]
    CONTROL_RATE_HZ_FIELD_NUMBER: _ClassVar[int]
    STATE_FIELD_NUMBER: _ClassVar[int]
    MOTORS_FIELD_NUMBER: _ClassVar[int]
    COMMANDABLE_JOINTS_FIELD_NUMBER: _ClassVar[int]
    name: str
    control_rate_hz: float
    state: GroupState
    motors: _containers.RepeatedCompositeFieldContainer[MotorAddress]
    commandable_joints: _containers.RepeatedScalarFieldContainer[str]
    def __init__(self, name: _Optional[str] = ..., control_rate_hz: _Optional[float] = ..., state: _Optional[_Union[GroupState, str]] = ..., motors: _Optional[_Iterable[_Union[MotorAddress, _Mapping]]] = ..., commandable_joints: _Optional[_Iterable[str]] = ...) -> None: ...

class ListHardwareRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class GetCamerasRequest(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class Camera(_message.Message):
    __slots__ = ("name", "width", "height", "fps", "source", "metadata_json")
    NAME_FIELD_NUMBER: _ClassVar[int]
    WIDTH_FIELD_NUMBER: _ClassVar[int]
    HEIGHT_FIELD_NUMBER: _ClassVar[int]
    FPS_FIELD_NUMBER: _ClassVar[int]
    SOURCE_FIELD_NUMBER: _ClassVar[int]
    METADATA_JSON_FIELD_NUMBER: _ClassVar[int]
    name: str
    width: int
    height: int
    fps: int
    source: str
    metadata_json: str
    def __init__(self, name: _Optional[str] = ..., width: _Optional[int] = ..., height: _Optional[int] = ..., fps: _Optional[int] = ..., source: _Optional[str] = ..., metadata_json: _Optional[str] = ...) -> None: ...

class LocalCameraSource(_message.Message):
    __slots__ = ("layout", "unixfd_socket")
    LAYOUT_FIELD_NUMBER: _ClassVar[int]
    UNIXFD_SOCKET_FIELD_NUMBER: _ClassVar[int]
    layout: CameraLayout
    unixfd_socket: str
    def __init__(self, layout: _Optional[_Union[CameraLayout, str]] = ..., unixfd_socket: _Optional[str] = ...) -> None: ...

class GetCamerasResponse(_message.Message):
    __slots__ = ("cameras", "local_sources")
    class LocalSourcesEntry(_message.Message):
        __slots__ = ("key", "value")
        KEY_FIELD_NUMBER: _ClassVar[int]
        VALUE_FIELD_NUMBER: _ClassVar[int]
        key: str
        value: LocalCameraSource
        def __init__(self, key: _Optional[str] = ..., value: _Optional[_Union[LocalCameraSource, _Mapping]] = ...) -> None: ...
    CAMERAS_FIELD_NUMBER: _ClassVar[int]
    LOCAL_SOURCES_FIELD_NUMBER: _ClassVar[int]
    cameras: _containers.RepeatedCompositeFieldContainer[Camera]
    local_sources: _containers.MessageMap[str, LocalCameraSource]
    def __init__(self, cameras: _Optional[_Iterable[_Union[Camera, _Mapping]]] = ..., local_sources: _Optional[_Mapping[str, LocalCameraSource]] = ...) -> None: ...

class WatchFramesRequest(_message.Message):
    __slots__ = ("name", "latest_only")
    NAME_FIELD_NUMBER: _ClassVar[int]
    LATEST_ONLY_FIELD_NUMBER: _ClassVar[int]
    name: str
    latest_only: bool
    def __init__(self, name: _Optional[str] = ..., latest_only: _Optional[bool] = ...) -> None: ...

class CameraFrame(_message.Message):
    __slots__ = ("name", "sequence", "capture_ns", "received_ns", "jpeg", "flags", "simulation_time_ns")
    NAME_FIELD_NUMBER: _ClassVar[int]
    SEQUENCE_FIELD_NUMBER: _ClassVar[int]
    CAPTURE_NS_FIELD_NUMBER: _ClassVar[int]
    RECEIVED_NS_FIELD_NUMBER: _ClassVar[int]
    JPEG_FIELD_NUMBER: _ClassVar[int]
    FLAGS_FIELD_NUMBER: _ClassVar[int]
    SIMULATION_TIME_NS_FIELD_NUMBER: _ClassVar[int]
    name: str
    sequence: int
    capture_ns: int
    received_ns: int
    jpeg: bytes
    flags: int
    simulation_time_ns: int
    def __init__(self, name: _Optional[str] = ..., sequence: _Optional[int] = ..., capture_ns: _Optional[int] = ..., received_ns: _Optional[int] = ..., jpeg: _Optional[bytes] = ..., flags: _Optional[int] = ..., simulation_time_ns: _Optional[int] = ...) -> None: ...

class WatchFramesResponse(_message.Message):
    __slots__ = ("frame",)
    FRAME_FIELD_NUMBER: _ClassVar[int]
    frame: CameraFrame
    def __init__(self, frame: _Optional[_Union[CameraFrame, _Mapping]] = ...) -> None: ...

class HandInfo(_message.Message):
    __slots__ = ("name", "model", "group", "bus", "can_id", "palm_frame", "axes", "mode")
    NAME_FIELD_NUMBER: _ClassVar[int]
    MODEL_FIELD_NUMBER: _ClassVar[int]
    GROUP_FIELD_NUMBER: _ClassVar[int]
    BUS_FIELD_NUMBER: _ClassVar[int]
    CAN_ID_FIELD_NUMBER: _ClassVar[int]
    PALM_FRAME_FIELD_NUMBER: _ClassVar[int]
    AXES_FIELD_NUMBER: _ClassVar[int]
    MODE_FIELD_NUMBER: _ClassVar[int]
    name: str
    model: str
    group: str
    bus: str
    can_id: int
    palm_frame: str
    axes: _containers.RepeatedScalarFieldContainer[str]
    mode: HandMode
    def __init__(self, name: _Optional[str] = ..., model: _Optional[str] = ..., group: _Optional[str] = ..., bus: _Optional[str] = ..., can_id: _Optional[int] = ..., palm_frame: _Optional[str] = ..., axes: _Optional[_Iterable[str]] = ..., mode: _Optional[_Union[HandMode, str]] = ...) -> None: ...

class GetHandStateRequest(_message.Message):
    __slots__ = ("name",)
    NAME_FIELD_NUMBER: _ClassVar[int]
    name: str
    def __init__(self, name: _Optional[str] = ...) -> None: ...

class HandSample(_message.Message):
    __slots__ = ("values", "received_monotonic_ns", "stale")
    VALUES_FIELD_NUMBER: _ClassVar[int]
    RECEIVED_MONOTONIC_NS_FIELD_NUMBER: _ClassVar[int]
    STALE_FIELD_NUMBER: _ClassVar[int]
    values: bytes
    received_monotonic_ns: int
    stale: bool
    def __init__(self, values: _Optional[bytes] = ..., received_monotonic_ns: _Optional[int] = ..., stale: _Optional[bool] = ...) -> None: ...

class GetHandStateResponse(_message.Message):
    __slots__ = ("positions", "faults", "captured_monotonic_ns")
    POSITIONS_FIELD_NUMBER: _ClassVar[int]
    FAULTS_FIELD_NUMBER: _ClassVar[int]
    CAPTURED_MONOTONIC_NS_FIELD_NUMBER: _ClassVar[int]
    positions: HandSample
    faults: HandSample
    captured_monotonic_ns: int
    def __init__(self, positions: _Optional[_Union[HandSample, _Mapping]] = ..., faults: _Optional[_Union[HandSample, _Mapping]] = ..., captured_monotonic_ns: _Optional[int] = ...) -> None: ...

class SetHandPositionsRequest(_message.Message):
    __slots__ = ("name", "lease_token", "positions", "valid_for_ms")
    NAME_FIELD_NUMBER: _ClassVar[int]
    LEASE_TOKEN_FIELD_NUMBER: _ClassVar[int]
    POSITIONS_FIELD_NUMBER: _ClassVar[int]
    VALID_FOR_MS_FIELD_NUMBER: _ClassVar[int]
    name: str
    lease_token: str
    positions: bytes
    valid_for_ms: int
    def __init__(self, name: _Optional[str] = ..., lease_token: _Optional[str] = ..., positions: _Optional[bytes] = ..., valid_for_ms: _Optional[int] = ...) -> None: ...

class SetHandPositionsResponse(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class ListHardwareResponse(_message.Message):
    __slots__ = ("buses", "motors", "groups", "serial_devices", "imus", "power_boards", "hands")
    BUSES_FIELD_NUMBER: _ClassVar[int]
    MOTORS_FIELD_NUMBER: _ClassVar[int]
    GROUPS_FIELD_NUMBER: _ClassVar[int]
    SERIAL_DEVICES_FIELD_NUMBER: _ClassVar[int]
    IMUS_FIELD_NUMBER: _ClassVar[int]
    POWER_BOARDS_FIELD_NUMBER: _ClassVar[int]
    HANDS_FIELD_NUMBER: _ClassVar[int]
    buses: _containers.RepeatedCompositeFieldContainer[BusInfo]
    motors: _containers.RepeatedCompositeFieldContainer[MotorInfo]
    groups: _containers.RepeatedCompositeFieldContainer[GroupInfo]
    serial_devices: _containers.RepeatedCompositeFieldContainer[SerialDeviceInfo]
    imus: _containers.RepeatedCompositeFieldContainer[ImuInfo]
    power_boards: _containers.RepeatedCompositeFieldContainer[PowerBoardInfo]
    hands: _containers.RepeatedCompositeFieldContainer[HandInfo]
    def __init__(self, buses: _Optional[_Iterable[_Union[BusInfo, _Mapping]]] = ..., motors: _Optional[_Iterable[_Union[MotorInfo, _Mapping]]] = ..., groups: _Optional[_Iterable[_Union[GroupInfo, _Mapping]]] = ..., serial_devices: _Optional[_Iterable[_Union[SerialDeviceInfo, _Mapping]]] = ..., imus: _Optional[_Iterable[_Union[ImuInfo, _Mapping]]] = ..., power_boards: _Optional[_Iterable[_Union[PowerBoardInfo, _Mapping]]] = ..., hands: _Optional[_Iterable[_Union[HandInfo, _Mapping]]] = ...) -> None: ...

class PowerBoardInfo(_message.Message):
    __slots__ = ("name", "serial_device", "profile", "stale_timeout_ms", "sync_period_ms", "status")
    NAME_FIELD_NUMBER: _ClassVar[int]
    SERIAL_DEVICE_FIELD_NUMBER: _ClassVar[int]
    PROFILE_FIELD_NUMBER: _ClassVar[int]
    STALE_TIMEOUT_MS_FIELD_NUMBER: _ClassVar[int]
    SYNC_PERIOD_MS_FIELD_NUMBER: _ClassVar[int]
    STATUS_FIELD_NUMBER: _ClassVar[int]
    name: str
    serial_device: str
    profile: str
    stale_timeout_ms: int
    sync_period_ms: int
    status: DeviceStatus
    def __init__(self, name: _Optional[str] = ..., serial_device: _Optional[str] = ..., profile: _Optional[str] = ..., stale_timeout_ms: _Optional[int] = ..., sync_period_ms: _Optional[int] = ..., status: _Optional[_Union[DeviceStatus, _Mapping]] = ...) -> None: ...

class PowerVoltageCurrent(_message.Message):
    __slots__ = ("voltage_v", "current_a")
    VOLTAGE_V_FIELD_NUMBER: _ClassVar[int]
    CURRENT_A_FIELD_NUMBER: _ClassVar[int]
    voltage_v: float
    current_a: float
    def __init__(self, voltage_v: _Optional[float] = ..., current_a: _Optional[float] = ...) -> None: ...

class PowerBattery(_message.Message):
    __slots__ = ("voltage_v", "current_a", "soc_percent")
    VOLTAGE_V_FIELD_NUMBER: _ClassVar[int]
    CURRENT_A_FIELD_NUMBER: _ClassVar[int]
    SOC_PERCENT_FIELD_NUMBER: _ClassVar[int]
    voltage_v: float
    current_a: float
    soc_percent: float
    def __init__(self, voltage_v: _Optional[float] = ..., current_a: _Optional[float] = ..., soc_percent: _Optional[float] = ...) -> None: ...

class PowerGpi(_message.Message):
    __slots__ = ("bits", "second_bits")
    BITS_FIELD_NUMBER: _ClassVar[int]
    SECOND_BITS_FIELD_NUMBER: _ClassVar[int]
    bits: int
    second_bits: int
    def __init__(self, bits: _Optional[int] = ..., second_bits: _Optional[int] = ...) -> None: ...

class PowerFlags(_message.Message):
    __slots__ = ("bits", "active_names")
    BITS_FIELD_NUMBER: _ClassVar[int]
    ACTIVE_NAMES_FIELD_NUMBER: _ClassVar[int]
    bits: int
    active_names: _containers.RepeatedScalarFieldContainer[str]
    def __init__(self, bits: _Optional[int] = ..., active_names: _Optional[_Iterable[str]] = ...) -> None: ...

class PowerIwc(_message.Message):
    __slots__ = ("info", "warning", "critical")
    INFO_FIELD_NUMBER: _ClassVar[int]
    WARNING_FIELD_NUMBER: _ClassVar[int]
    CRITICAL_FIELD_NUMBER: _ClassVar[int]
    info: PowerFlags
    warning: PowerFlags
    critical: PowerFlags
    def __init__(self, info: _Optional[_Union[PowerFlags, _Mapping]] = ..., warning: _Optional[_Union[PowerFlags, _Mapping]] = ..., critical: _Optional[_Union[PowerFlags, _Mapping]] = ...) -> None: ...

class PowerLegacyFault(_message.Message):
    __slots__ = ("alarm", "fault")
    ALARM_FIELD_NUMBER: _ClassVar[int]
    FAULT_FIELD_NUMBER: _ClassVar[int]
    alarm: PowerFlags
    fault: PowerFlags
    def __init__(self, alarm: _Optional[_Union[PowerFlags, _Mapping]] = ..., fault: _Optional[_Union[PowerFlags, _Mapping]] = ...) -> None: ...

class PowerEnvironment(_message.Message):
    __slots__ = ("temperature_c", "pressure_pa")
    TEMPERATURE_C_FIELD_NUMBER: _ClassVar[int]
    PRESSURE_PA_FIELD_NUMBER: _ClassVar[int]
    temperature_c: float
    pressure_pa: float
    def __init__(self, temperature_c: _Optional[float] = ..., pressure_pa: _Optional[float] = ...) -> None: ...

class PowerLocalRails(_message.Message):
    __slots__ = ("rail_20v0", "rail_5v0", "rail_3v3")
    RAIL_20V0_FIELD_NUMBER: _ClassVar[int]
    RAIL_5V0_FIELD_NUMBER: _ClassVar[int]
    RAIL_3V3_FIELD_NUMBER: _ClassVar[int]
    rail_20v0: PowerVoltageCurrent
    rail_5v0: PowerVoltageCurrent
    rail_3v3: PowerVoltageCurrent
    def __init__(self, rail_20v0: _Optional[_Union[PowerVoltageCurrent, _Mapping]] = ..., rail_5v0: _Optional[_Union[PowerVoltageCurrent, _Mapping]] = ..., rail_3v3: _Optional[_Union[PowerVoltageCurrent, _Mapping]] = ...) -> None: ...

class PowerEncoder(_message.Message):
    __slots__ = ("left_rpm", "right_rpm")
    LEFT_RPM_FIELD_NUMBER: _ClassVar[int]
    RIGHT_RPM_FIELD_NUMBER: _ClassVar[int]
    left_rpm: float
    right_rpm: float
    def __init__(self, left_rpm: _Optional[float] = ..., right_rpm: _Optional[float] = ...) -> None: ...

class PowerBoardSample(_message.Message):
    __slots__ = ("sequence", "sample_age_ms", "stale", "battery", "gpi", "iwc", "legacy_fault", "environment", "local_rails", "motor_rail", "tick_count", "encoder")
    SEQUENCE_FIELD_NUMBER: _ClassVar[int]
    SAMPLE_AGE_MS_FIELD_NUMBER: _ClassVar[int]
    STALE_FIELD_NUMBER: _ClassVar[int]
    BATTERY_FIELD_NUMBER: _ClassVar[int]
    GPI_FIELD_NUMBER: _ClassVar[int]
    IWC_FIELD_NUMBER: _ClassVar[int]
    LEGACY_FAULT_FIELD_NUMBER: _ClassVar[int]
    ENVIRONMENT_FIELD_NUMBER: _ClassVar[int]
    LOCAL_RAILS_FIELD_NUMBER: _ClassVar[int]
    MOTOR_RAIL_FIELD_NUMBER: _ClassVar[int]
    TICK_COUNT_FIELD_NUMBER: _ClassVar[int]
    ENCODER_FIELD_NUMBER: _ClassVar[int]
    sequence: int
    sample_age_ms: int
    stale: bool
    battery: PowerBattery
    gpi: PowerGpi
    iwc: PowerIwc
    legacy_fault: PowerLegacyFault
    environment: PowerEnvironment
    local_rails: PowerLocalRails
    motor_rail: PowerVoltageCurrent
    tick_count: int
    encoder: PowerEncoder
    def __init__(self, sequence: _Optional[int] = ..., sample_age_ms: _Optional[int] = ..., stale: _Optional[bool] = ..., battery: _Optional[_Union[PowerBattery, _Mapping]] = ..., gpi: _Optional[_Union[PowerGpi, _Mapping]] = ..., iwc: _Optional[_Union[PowerIwc, _Mapping]] = ..., legacy_fault: _Optional[_Union[PowerLegacyFault, _Mapping]] = ..., environment: _Optional[_Union[PowerEnvironment, _Mapping]] = ..., local_rails: _Optional[_Union[PowerLocalRails, _Mapping]] = ..., motor_rail: _Optional[_Union[PowerVoltageCurrent, _Mapping]] = ..., tick_count: _Optional[int] = ..., encoder: _Optional[_Union[PowerEncoder, _Mapping]] = ...) -> None: ...

class PowerBoardTelemetry(_message.Message):
    __slots__ = ("board_name", "connection_generation", "status", "samples", "invalid_frames", "unknown_frames")
    BOARD_NAME_FIELD_NUMBER: _ClassVar[int]
    CONNECTION_GENERATION_FIELD_NUMBER: _ClassVar[int]
    STATUS_FIELD_NUMBER: _ClassVar[int]
    SAMPLES_FIELD_NUMBER: _ClassVar[int]
    INVALID_FRAMES_FIELD_NUMBER: _ClassVar[int]
    UNKNOWN_FRAMES_FIELD_NUMBER: _ClassVar[int]
    board_name: str
    connection_generation: int
    status: DeviceStatus
    samples: _containers.RepeatedCompositeFieldContainer[PowerBoardSample]
    invalid_frames: int
    unknown_frames: int
    def __init__(self, board_name: _Optional[str] = ..., connection_generation: _Optional[int] = ..., status: _Optional[_Union[DeviceStatus, _Mapping]] = ..., samples: _Optional[_Iterable[_Union[PowerBoardSample, _Mapping]]] = ..., invalid_frames: _Optional[int] = ..., unknown_frames: _Optional[int] = ...) -> None: ...

class AcquireLeaseRequest(_message.Message):
    __slots__ = ("group", "client_name", "requested_duration_ms")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    CLIENT_NAME_FIELD_NUMBER: _ClassVar[int]
    REQUESTED_DURATION_MS_FIELD_NUMBER: _ClassVar[int]
    group: str
    client_name: str
    requested_duration_ms: int
    def __init__(self, group: _Optional[str] = ..., client_name: _Optional[str] = ..., requested_duration_ms: _Optional[int] = ...) -> None: ...

class AcquireLeaseResponse(_message.Message):
    __slots__ = ("group", "token", "expires_in_ms")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    TOKEN_FIELD_NUMBER: _ClassVar[int]
    EXPIRES_IN_MS_FIELD_NUMBER: _ClassVar[int]
    group: str
    token: str
    expires_in_ms: int
    def __init__(self, group: _Optional[str] = ..., token: _Optional[str] = ..., expires_in_ms: _Optional[int] = ...) -> None: ...

class RenewLeaseRequest(_message.Message):
    __slots__ = ("token", "requested_duration_ms")
    TOKEN_FIELD_NUMBER: _ClassVar[int]
    REQUESTED_DURATION_MS_FIELD_NUMBER: _ClassVar[int]
    token: str
    requested_duration_ms: int
    def __init__(self, token: _Optional[str] = ..., requested_duration_ms: _Optional[int] = ...) -> None: ...

class RenewLeaseResponse(_message.Message):
    __slots__ = ("group", "token", "expires_in_ms")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    TOKEN_FIELD_NUMBER: _ClassVar[int]
    EXPIRES_IN_MS_FIELD_NUMBER: _ClassVar[int]
    group: str
    token: str
    expires_in_ms: int
    def __init__(self, group: _Optional[str] = ..., token: _Optional[str] = ..., expires_in_ms: _Optional[int] = ...) -> None: ...

class ReleaseLeaseRequest(_message.Message):
    __slots__ = ("token",)
    TOKEN_FIELD_NUMBER: _ClassVar[int]
    token: str
    def __init__(self, token: _Optional[str] = ...) -> None: ...

class ReleaseLeaseResponse(_message.Message):
    __slots__ = ("state",)
    STATE_FIELD_NUMBER: _ClassVar[int]
    state: GroupState
    def __init__(self, state: _Optional[_Union[GroupState, str]] = ...) -> None: ...

class EnableGroupRequest(_message.Message):
    __slots__ = ("group", "lease_token")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    LEASE_TOKEN_FIELD_NUMBER: _ClassVar[int]
    group: str
    lease_token: str
    def __init__(self, group: _Optional[str] = ..., lease_token: _Optional[str] = ...) -> None: ...

class EnableGroupResponse(_message.Message):
    __slots__ = ("state",)
    STATE_FIELD_NUMBER: _ClassVar[int]
    state: GroupState
    def __init__(self, state: _Optional[_Union[GroupState, str]] = ...) -> None: ...

class StartControlRequest(_message.Message):
    __slots__ = ("group", "lease_token", "valid_for_ms", "commands")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    LEASE_TOKEN_FIELD_NUMBER: _ClassVar[int]
    VALID_FOR_MS_FIELD_NUMBER: _ClassVar[int]
    COMMANDS_FIELD_NUMBER: _ClassVar[int]
    group: str
    lease_token: str
    valid_for_ms: int
    commands: _containers.RepeatedCompositeFieldContainer[MotorCommand]
    def __init__(self, group: _Optional[str] = ..., lease_token: _Optional[str] = ..., valid_for_ms: _Optional[int] = ..., commands: _Optional[_Iterable[_Union[MotorCommand, _Mapping]]] = ...) -> None: ...

class StartControlResponse(_message.Message):
    __slots__ = ("state",)
    STATE_FIELD_NUMBER: _ClassVar[int]
    state: GroupState
    def __init__(self, state: _Optional[_Union[GroupState, str]] = ...) -> None: ...

class StartJointReferenceControlRequest(_message.Message):
    __slots__ = ("group", "lease_token", "valid_for_ms", "commands", "motor_gains")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    LEASE_TOKEN_FIELD_NUMBER: _ClassVar[int]
    VALID_FOR_MS_FIELD_NUMBER: _ClassVar[int]
    COMMANDS_FIELD_NUMBER: _ClassVar[int]
    MOTOR_GAINS_FIELD_NUMBER: _ClassVar[int]
    group: str
    lease_token: str
    valid_for_ms: int
    commands: _containers.RepeatedCompositeFieldContainer[JointCommand]
    motor_gains: _containers.RepeatedCompositeFieldContainer[MotorGains]
    def __init__(self, group: _Optional[str] = ..., lease_token: _Optional[str] = ..., valid_for_ms: _Optional[int] = ..., commands: _Optional[_Iterable[_Union[JointCommand, _Mapping]]] = ..., motor_gains: _Optional[_Iterable[_Union[MotorGains, _Mapping]]] = ...) -> None: ...

class StopControlRequest(_message.Message):
    __slots__ = ("group", "lease_token")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    LEASE_TOKEN_FIELD_NUMBER: _ClassVar[int]
    group: str
    lease_token: str
    def __init__(self, group: _Optional[str] = ..., lease_token: _Optional[str] = ...) -> None: ...

class StopControlResponse(_message.Message):
    __slots__ = ("state",)
    STATE_FIELD_NUMBER: _ClassVar[int]
    state: GroupState
    def __init__(self, state: _Optional[_Union[GroupState, str]] = ...) -> None: ...

class DisableGroupRequest(_message.Message):
    __slots__ = ("group", "lease_token")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    LEASE_TOKEN_FIELD_NUMBER: _ClassVar[int]
    group: str
    lease_token: str
    def __init__(self, group: _Optional[str] = ..., lease_token: _Optional[str] = ...) -> None: ...

class DisableGroupResponse(_message.Message):
    __slots__ = ("state",)
    STATE_FIELD_NUMBER: _ClassVar[int]
    state: GroupState
    def __init__(self, state: _Optional[_Union[GroupState, str]] = ...) -> None: ...

class RecoverGroupRequest(_message.Message):
    __slots__ = ("group", "lease_token")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    LEASE_TOKEN_FIELD_NUMBER: _ClassVar[int]
    group: str
    lease_token: str
    def __init__(self, group: _Optional[str] = ..., lease_token: _Optional[str] = ...) -> None: ...

class RecoverGroupResponse(_message.Message):
    __slots__ = ("state",)
    STATE_FIELD_NUMBER: _ClassVar[int]
    state: GroupState
    def __init__(self, state: _Optional[_Union[GroupState, str]] = ...) -> None: ...

class MotorCommand(_message.Message):
    __slots__ = ("motor_name", "position", "velocity", "torque_feedforward", "kp", "kd")
    MOTOR_NAME_FIELD_NUMBER: _ClassVar[int]
    POSITION_FIELD_NUMBER: _ClassVar[int]
    VELOCITY_FIELD_NUMBER: _ClassVar[int]
    TORQUE_FEEDFORWARD_FIELD_NUMBER: _ClassVar[int]
    KP_FIELD_NUMBER: _ClassVar[int]
    KD_FIELD_NUMBER: _ClassVar[int]
    motor_name: str
    position: float
    velocity: float
    torque_feedforward: float
    kp: float
    kd: float
    def __init__(self, motor_name: _Optional[str] = ..., position: _Optional[float] = ..., velocity: _Optional[float] = ..., torque_feedforward: _Optional[float] = ..., kp: _Optional[float] = ..., kd: _Optional[float] = ...) -> None: ...

class JointCommand(_message.Message):
    __slots__ = ("joint_name", "position", "velocity", "torque_feedforward")
    JOINT_NAME_FIELD_NUMBER: _ClassVar[int]
    POSITION_FIELD_NUMBER: _ClassVar[int]
    VELOCITY_FIELD_NUMBER: _ClassVar[int]
    TORQUE_FEEDFORWARD_FIELD_NUMBER: _ClassVar[int]
    joint_name: str
    position: float
    velocity: float
    torque_feedforward: float
    def __init__(self, joint_name: _Optional[str] = ..., position: _Optional[float] = ..., velocity: _Optional[float] = ..., torque_feedforward: _Optional[float] = ...) -> None: ...

class MotorGains(_message.Message):
    __slots__ = ("motor_name", "kp", "kd")
    MOTOR_NAME_FIELD_NUMBER: _ClassVar[int]
    KP_FIELD_NUMBER: _ClassVar[int]
    KD_FIELD_NUMBER: _ClassVar[int]
    motor_name: str
    kp: float
    kd: float
    def __init__(self, motor_name: _Optional[str] = ..., kp: _Optional[float] = ..., kd: _Optional[float] = ...) -> None: ...

class StreamCommandsRequest(_message.Message):
    __slots__ = ("group", "lease_token", "sequence", "valid_for_ms", "commands")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    LEASE_TOKEN_FIELD_NUMBER: _ClassVar[int]
    SEQUENCE_FIELD_NUMBER: _ClassVar[int]
    VALID_FOR_MS_FIELD_NUMBER: _ClassVar[int]
    COMMANDS_FIELD_NUMBER: _ClassVar[int]
    group: str
    lease_token: str
    sequence: int
    valid_for_ms: int
    commands: _containers.RepeatedCompositeFieldContainer[MotorCommand]
    def __init__(self, group: _Optional[str] = ..., lease_token: _Optional[str] = ..., sequence: _Optional[int] = ..., valid_for_ms: _Optional[int] = ..., commands: _Optional[_Iterable[_Union[MotorCommand, _Mapping]]] = ...) -> None: ...

class StreamJointReferencesRequest(_message.Message):
    __slots__ = ("group", "lease_token", "sequence", "valid_for_ms", "commands", "motor_gains")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    LEASE_TOKEN_FIELD_NUMBER: _ClassVar[int]
    SEQUENCE_FIELD_NUMBER: _ClassVar[int]
    VALID_FOR_MS_FIELD_NUMBER: _ClassVar[int]
    COMMANDS_FIELD_NUMBER: _ClassVar[int]
    MOTOR_GAINS_FIELD_NUMBER: _ClassVar[int]
    group: str
    lease_token: str
    sequence: int
    valid_for_ms: int
    commands: _containers.RepeatedCompositeFieldContainer[JointCommand]
    motor_gains: _containers.RepeatedCompositeFieldContainer[MotorGains]
    def __init__(self, group: _Optional[str] = ..., lease_token: _Optional[str] = ..., sequence: _Optional[int] = ..., valid_for_ms: _Optional[int] = ..., commands: _Optional[_Iterable[_Union[JointCommand, _Mapping]]] = ..., motor_gains: _Optional[_Iterable[_Union[MotorGains, _Mapping]]] = ...) -> None: ...

class StreamCommandsResponse(_message.Message):
    __slots__ = ("group", "sequence", "result", "detail", "state")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    SEQUENCE_FIELD_NUMBER: _ClassVar[int]
    RESULT_FIELD_NUMBER: _ClassVar[int]
    DETAIL_FIELD_NUMBER: _ClassVar[int]
    STATE_FIELD_NUMBER: _ClassVar[int]
    group: str
    sequence: int
    result: CommandResult
    detail: str
    state: GroupState
    def __init__(self, group: _Optional[str] = ..., sequence: _Optional[int] = ..., result: _Optional[_Union[CommandResult, str]] = ..., detail: _Optional[str] = ..., state: _Optional[_Union[GroupState, str]] = ...) -> None: ...

class WatchTelemetryRequest(_message.Message):
    __slots__ = ("groups", "include_motors", "include_imu", "include_health", "imus", "include_command_policy_events", "include_power_boards", "power_boards")
    GROUPS_FIELD_NUMBER: _ClassVar[int]
    INCLUDE_MOTORS_FIELD_NUMBER: _ClassVar[int]
    INCLUDE_IMU_FIELD_NUMBER: _ClassVar[int]
    INCLUDE_HEALTH_FIELD_NUMBER: _ClassVar[int]
    IMUS_FIELD_NUMBER: _ClassVar[int]
    INCLUDE_COMMAND_POLICY_EVENTS_FIELD_NUMBER: _ClassVar[int]
    INCLUDE_POWER_BOARDS_FIELD_NUMBER: _ClassVar[int]
    POWER_BOARDS_FIELD_NUMBER: _ClassVar[int]
    groups: _containers.RepeatedScalarFieldContainer[str]
    include_motors: bool
    include_imu: bool
    include_health: bool
    imus: _containers.RepeatedScalarFieldContainer[str]
    include_command_policy_events: bool
    include_power_boards: bool
    power_boards: _containers.RepeatedScalarFieldContainer[str]
    def __init__(self, groups: _Optional[_Iterable[str]] = ..., include_motors: _Optional[bool] = ..., include_imu: _Optional[bool] = ..., include_health: _Optional[bool] = ..., imus: _Optional[_Iterable[str]] = ..., include_command_policy_events: _Optional[bool] = ..., include_power_boards: _Optional[bool] = ..., power_boards: _Optional[_Iterable[str]] = ...) -> None: ...

class MotorTelemetry(_message.Message):
    __slots__ = ("group", "motor_name", "position", "velocity", "torque", "temperature", "fault_bits", "mode_status", "feedback_age_ms")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    MOTOR_NAME_FIELD_NUMBER: _ClassVar[int]
    POSITION_FIELD_NUMBER: _ClassVar[int]
    VELOCITY_FIELD_NUMBER: _ClassVar[int]
    TORQUE_FIELD_NUMBER: _ClassVar[int]
    TEMPERATURE_FIELD_NUMBER: _ClassVar[int]
    FAULT_BITS_FIELD_NUMBER: _ClassVar[int]
    MODE_STATUS_FIELD_NUMBER: _ClassVar[int]
    FEEDBACK_AGE_MS_FIELD_NUMBER: _ClassVar[int]
    group: str
    motor_name: str
    position: float
    velocity: float
    torque: float
    temperature: float
    fault_bits: int
    mode_status: int
    feedback_age_ms: int
    def __init__(self, group: _Optional[str] = ..., motor_name: _Optional[str] = ..., position: _Optional[float] = ..., velocity: _Optional[float] = ..., torque: _Optional[float] = ..., temperature: _Optional[float] = ..., fault_bits: _Optional[int] = ..., mode_status: _Optional[int] = ..., feedback_age_ms: _Optional[int] = ...) -> None: ...

class ImuTelemetry(_message.Message):
    __slots__ = ("imu_name", "orientation", "angular_velocity", "linear_acceleration", "device_timestamp_ms", "sample_age_ms")
    IMU_NAME_FIELD_NUMBER: _ClassVar[int]
    ORIENTATION_FIELD_NUMBER: _ClassVar[int]
    ANGULAR_VELOCITY_FIELD_NUMBER: _ClassVar[int]
    LINEAR_ACCELERATION_FIELD_NUMBER: _ClassVar[int]
    DEVICE_TIMESTAMP_MS_FIELD_NUMBER: _ClassVar[int]
    SAMPLE_AGE_MS_FIELD_NUMBER: _ClassVar[int]
    imu_name: str
    orientation: Quaternion
    angular_velocity: Vector3
    linear_acceleration: Vector3
    device_timestamp_ms: int
    sample_age_ms: int
    def __init__(self, imu_name: _Optional[str] = ..., orientation: _Optional[_Union[Quaternion, _Mapping]] = ..., angular_velocity: _Optional[_Union[Vector3, _Mapping]] = ..., linear_acceleration: _Optional[_Union[Vector3, _Mapping]] = ..., device_timestamp_ms: _Optional[int] = ..., sample_age_ms: _Optional[int] = ...) -> None: ...

class Quaternion(_message.Message):
    __slots__ = ("x", "y", "z", "w")
    X_FIELD_NUMBER: _ClassVar[int]
    Y_FIELD_NUMBER: _ClassVar[int]
    Z_FIELD_NUMBER: _ClassVar[int]
    W_FIELD_NUMBER: _ClassVar[int]
    x: float
    y: float
    z: float
    w: float
    def __init__(self, x: _Optional[float] = ..., y: _Optional[float] = ..., z: _Optional[float] = ..., w: _Optional[float] = ...) -> None: ...

class Vector3(_message.Message):
    __slots__ = ("x", "y", "z")
    X_FIELD_NUMBER: _ClassVar[int]
    Y_FIELD_NUMBER: _ClassVar[int]
    Z_FIELD_NUMBER: _ClassVar[int]
    x: float
    y: float
    z: float
    def __init__(self, x: _Optional[float] = ..., y: _Optional[float] = ..., z: _Optional[float] = ...) -> None: ...

class GroupTelemetry(_message.Message):
    __slots__ = ("group", "state", "command_count", "control_tick", "jitter_us", "detail", "cause")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    STATE_FIELD_NUMBER: _ClassVar[int]
    COMMAND_COUNT_FIELD_NUMBER: _ClassVar[int]
    CONTROL_TICK_FIELD_NUMBER: _ClassVar[int]
    JITTER_US_FIELD_NUMBER: _ClassVar[int]
    DETAIL_FIELD_NUMBER: _ClassVar[int]
    CAUSE_FIELD_NUMBER: _ClassVar[int]
    group: str
    state: GroupState
    command_count: int
    control_tick: int
    jitter_us: int
    detail: str
    cause: GroupCause
    def __init__(self, group: _Optional[str] = ..., state: _Optional[_Union[GroupState, str]] = ..., command_count: _Optional[int] = ..., control_tick: _Optional[int] = ..., jitter_us: _Optional[int] = ..., detail: _Optional[str] = ..., cause: _Optional[_Union[GroupCause, str]] = ...) -> None: ...

class CommandPolicyTelemetry(_message.Message):
    __slots__ = ("group", "motor_name", "check", "behavior", "detail", "command_modified", "command_rejected", "fault_response")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    MOTOR_NAME_FIELD_NUMBER: _ClassVar[int]
    CHECK_FIELD_NUMBER: _ClassVar[int]
    BEHAVIOR_FIELD_NUMBER: _ClassVar[int]
    DETAIL_FIELD_NUMBER: _ClassVar[int]
    COMMAND_MODIFIED_FIELD_NUMBER: _ClassVar[int]
    COMMAND_REJECTED_FIELD_NUMBER: _ClassVar[int]
    FAULT_RESPONSE_FIELD_NUMBER: _ClassVar[int]
    group: str
    motor_name: str
    check: CommandPolicyCheck
    behavior: CommandBehavior
    detail: str
    command_modified: bool
    command_rejected: bool
    fault_response: FaultResponse
    def __init__(self, group: _Optional[str] = ..., motor_name: _Optional[str] = ..., check: _Optional[_Union[CommandPolicyCheck, str]] = ..., behavior: _Optional[_Union[CommandBehavior, str]] = ..., detail: _Optional[str] = ..., command_modified: _Optional[bool] = ..., command_rejected: _Optional[bool] = ..., fault_response: _Optional[_Union[FaultResponse, str]] = ...) -> None: ...

class HealthTelemetry(_message.Message):
    __slots__ = ("component", "device_status", "dropped_events")
    COMPONENT_FIELD_NUMBER: _ClassVar[int]
    DEVICE_STATUS_FIELD_NUMBER: _ClassVar[int]
    DROPPED_EVENTS_FIELD_NUMBER: _ClassVar[int]
    component: str
    device_status: DeviceStatus
    dropped_events: int
    def __init__(self, component: _Optional[str] = ..., device_status: _Optional[_Union[DeviceStatus, _Mapping]] = ..., dropped_events: _Optional[int] = ...) -> None: ...

class WatchTelemetryResponse(_message.Message):
    __slots__ = ("monotonic_ns", "motor", "imu", "group", "health", "command_policy", "power_board")
    MONOTONIC_NS_FIELD_NUMBER: _ClassVar[int]
    MOTOR_FIELD_NUMBER: _ClassVar[int]
    IMU_FIELD_NUMBER: _ClassVar[int]
    GROUP_FIELD_NUMBER: _ClassVar[int]
    HEALTH_FIELD_NUMBER: _ClassVar[int]
    COMMAND_POLICY_FIELD_NUMBER: _ClassVar[int]
    POWER_BOARD_FIELD_NUMBER: _ClassVar[int]
    monotonic_ns: int
    motor: MotorTelemetry
    imu: ImuTelemetry
    group: GroupTelemetry
    health: HealthTelemetry
    command_policy: CommandPolicyTelemetry
    power_board: PowerBoardTelemetry
    def __init__(self, monotonic_ns: _Optional[int] = ..., motor: _Optional[_Union[MotorTelemetry, _Mapping]] = ..., imu: _Optional[_Union[ImuTelemetry, _Mapping]] = ..., group: _Optional[_Union[GroupTelemetry, _Mapping]] = ..., health: _Optional[_Union[HealthTelemetry, _Mapping]] = ..., command_policy: _Optional[_Union[CommandPolicyTelemetry, _Mapping]] = ..., power_board: _Optional[_Union[PowerBoardTelemetry, _Mapping]] = ...) -> None: ...

class GetStateFrameRequest(_message.Message):
    __slots__ = ("groups", "imus", "exclude_imus")
    GROUPS_FIELD_NUMBER: _ClassVar[int]
    IMUS_FIELD_NUMBER: _ClassVar[int]
    EXCLUDE_IMUS_FIELD_NUMBER: _ClassVar[int]
    groups: _containers.RepeatedScalarFieldContainer[str]
    imus: _containers.RepeatedScalarFieldContainer[str]
    exclude_imus: bool
    def __init__(self, groups: _Optional[_Iterable[str]] = ..., imus: _Optional[_Iterable[str]] = ..., exclude_imus: _Optional[bool] = ...) -> None: ...

class StateMotor(_message.Message):
    __slots__ = ("group", "motor_name", "position", "velocity", "torque", "temperature", "fault_bits", "mode_status", "sample_monotonic_ns", "sample_age_ns")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    MOTOR_NAME_FIELD_NUMBER: _ClassVar[int]
    POSITION_FIELD_NUMBER: _ClassVar[int]
    VELOCITY_FIELD_NUMBER: _ClassVar[int]
    TORQUE_FIELD_NUMBER: _ClassVar[int]
    TEMPERATURE_FIELD_NUMBER: _ClassVar[int]
    FAULT_BITS_FIELD_NUMBER: _ClassVar[int]
    MODE_STATUS_FIELD_NUMBER: _ClassVar[int]
    SAMPLE_MONOTONIC_NS_FIELD_NUMBER: _ClassVar[int]
    SAMPLE_AGE_NS_FIELD_NUMBER: _ClassVar[int]
    group: str
    motor_name: str
    position: float
    velocity: float
    torque: float
    temperature: float
    fault_bits: int
    mode_status: int
    sample_monotonic_ns: int
    sample_age_ns: int
    def __init__(self, group: _Optional[str] = ..., motor_name: _Optional[str] = ..., position: _Optional[float] = ..., velocity: _Optional[float] = ..., torque: _Optional[float] = ..., temperature: _Optional[float] = ..., fault_bits: _Optional[int] = ..., mode_status: _Optional[int] = ..., sample_monotonic_ns: _Optional[int] = ..., sample_age_ns: _Optional[int] = ...) -> None: ...

class StateImu(_message.Message):
    __slots__ = ("imu_name", "orientation", "angular_velocity", "linear_acceleration", "device_timestamp_ms", "sample_monotonic_ns", "sample_age_ns")
    IMU_NAME_FIELD_NUMBER: _ClassVar[int]
    ORIENTATION_FIELD_NUMBER: _ClassVar[int]
    ANGULAR_VELOCITY_FIELD_NUMBER: _ClassVar[int]
    LINEAR_ACCELERATION_FIELD_NUMBER: _ClassVar[int]
    DEVICE_TIMESTAMP_MS_FIELD_NUMBER: _ClassVar[int]
    SAMPLE_MONOTONIC_NS_FIELD_NUMBER: _ClassVar[int]
    SAMPLE_AGE_NS_FIELD_NUMBER: _ClassVar[int]
    imu_name: str
    orientation: Quaternion
    angular_velocity: Vector3
    linear_acceleration: Vector3
    device_timestamp_ms: int
    sample_monotonic_ns: int
    sample_age_ns: int
    def __init__(self, imu_name: _Optional[str] = ..., orientation: _Optional[_Union[Quaternion, _Mapping]] = ..., angular_velocity: _Optional[_Union[Vector3, _Mapping]] = ..., linear_acceleration: _Optional[_Union[Vector3, _Mapping]] = ..., device_timestamp_ms: _Optional[int] = ..., sample_monotonic_ns: _Optional[int] = ..., sample_age_ns: _Optional[int] = ...) -> None: ...

class StateGroup(_message.Message):
    __slots__ = ("group", "state", "command_count", "control_tick", "jitter_us", "detail", "cause", "sample_monotonic_ns", "sample_age_ns")
    GROUP_FIELD_NUMBER: _ClassVar[int]
    STATE_FIELD_NUMBER: _ClassVar[int]
    COMMAND_COUNT_FIELD_NUMBER: _ClassVar[int]
    CONTROL_TICK_FIELD_NUMBER: _ClassVar[int]
    JITTER_US_FIELD_NUMBER: _ClassVar[int]
    DETAIL_FIELD_NUMBER: _ClassVar[int]
    CAUSE_FIELD_NUMBER: _ClassVar[int]
    SAMPLE_MONOTONIC_NS_FIELD_NUMBER: _ClassVar[int]
    SAMPLE_AGE_NS_FIELD_NUMBER: _ClassVar[int]
    group: str
    state: GroupState
    command_count: int
    control_tick: int
    jitter_us: int
    detail: str
    cause: GroupCause
    sample_monotonic_ns: int
    sample_age_ns: int
    def __init__(self, group: _Optional[str] = ..., state: _Optional[_Union[GroupState, str]] = ..., command_count: _Optional[int] = ..., control_tick: _Optional[int] = ..., jitter_us: _Optional[int] = ..., detail: _Optional[str] = ..., cause: _Optional[_Union[GroupCause, str]] = ..., sample_monotonic_ns: _Optional[int] = ..., sample_age_ns: _Optional[int] = ...) -> None: ...

class GetStateFrameResponse(_message.Message):
    __slots__ = ("captured_monotonic_ns", "motors", "imus", "groups", "oldest_sample_age_ns", "sample_span_ns")
    CAPTURED_MONOTONIC_NS_FIELD_NUMBER: _ClassVar[int]
    MOTORS_FIELD_NUMBER: _ClassVar[int]
    IMUS_FIELD_NUMBER: _ClassVar[int]
    GROUPS_FIELD_NUMBER: _ClassVar[int]
    OLDEST_SAMPLE_AGE_NS_FIELD_NUMBER: _ClassVar[int]
    SAMPLE_SPAN_NS_FIELD_NUMBER: _ClassVar[int]
    captured_monotonic_ns: int
    motors: _containers.RepeatedCompositeFieldContainer[StateMotor]
    imus: _containers.RepeatedCompositeFieldContainer[StateImu]
    groups: _containers.RepeatedCompositeFieldContainer[StateGroup]
    oldest_sample_age_ns: int
    sample_span_ns: int
    def __init__(self, captured_monotonic_ns: _Optional[int] = ..., motors: _Optional[_Iterable[_Union[StateMotor, _Mapping]]] = ..., imus: _Optional[_Iterable[_Union[StateImu, _Mapping]]] = ..., groups: _Optional[_Iterable[_Union[StateGroup, _Mapping]]] = ..., oldest_sample_age_ns: _Optional[int] = ..., sample_span_ns: _Optional[int] = ...) -> None: ...

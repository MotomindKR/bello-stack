//! Managed hardware inventory, motor-group control, and telemetry.

mod camera;
mod command;
mod control;
mod duration;
mod endpoint;
mod enum_value;
mod error;
mod frame;
mod inventory;
mod lease;
mod maintenance;
mod power;
mod robot;
mod state;
mod state_frame;
mod telemetry;
mod unary;

pub use bello_hardware_api::{
    CommandBehavior, CommandPolicyCheck, CommandResult, DeviceState, FaultResponse,
    GetHandStateResponse as HandState, GroupCause, GroupState, HandInfo, HandMode, HandSample,
};
pub use command::CommandReceipt;
pub use control::{ControlOptions, ControlSession, ControlState};
pub use endpoint::{ConnectOptions, TlsOptions};
pub use enum_value::EnumValue;
pub use error::Error;
pub use frame::{CommandFrame, CoordinateTarget, JointTarget, MotorGains};
pub use inventory::{BusInfo, DeviceStatus, ImuInfo, Motor, MotorLimits, SerialDeviceInfo};
pub(crate) use lease::GroupLease;
pub use lease::LeaseStatus;
pub use power::{PowerBoard, PowerBoardSnapshot, PowerReading, PowerSample};
pub use robot::{MotorGroup, Robot};
pub use state::{
    CommandPolicySnapshot, GroupSnapshot, HealthSnapshot, ImuSnapshot, MotorSnapshot, Quaternion,
    RobotState, RobotStateChange, RobotStates, StateStreamOptions, Vector3,
};
pub use tonic::Code as RpcCode;

pub use camera::{CameraCatalog, CameraFrame, FrameMode};
pub use maintenance::{
    Maintenance, MotorConfigurationKind, MotorConfigurationPhase, MotorConfigurationStatus,
};
pub use state::TelemetryEvent;
pub use state_frame::{
    HardwareStateFrame, StateFrameGroup, StateFrameImu, StateFrameMotor, StateFrameOptions,
};
pub use telemetry::{TelemetryKind, TelemetryOptions, TelemetryStream};

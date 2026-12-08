use thiserror::Error;

use super::MotorName;

#[derive(Clone, Debug, Error, PartialEq)]
pub enum SafetyViolation {
    #[error("non-finite {field}")]
    NonFinite { field: &'static str },
    #[error("position outside safe limit")]
    PositionLimit,
    #[error("velocity outside safe limit")]
    VelocityLimit,
    #[error("torque outside safe limit")]
    TorqueLimit,
    #[error("position step exceeds limit")]
    PositionStep,
}

#[derive(Clone, Debug, Error, PartialEq)]
pub enum CommandError {
    #[error("unknown motor group")]
    UnknownGroup,
    #[error("control lease was lost before the command could be applied")]
    LeaseLost,
    #[error("group must be Running")]
    InvalidState,
    #[error("command space differs from the active control session")]
    WrongCommandSpace,
    #[error("this group does not support joint control")]
    JointControlUnavailable,
    #[error("invalid joint command: {0}")]
    InvalidJointCommand(String),
    #[error("joint control requires fresh motor feedback")]
    StaleJointFeedback,
    #[error("invalid measured joint state: {0}")]
    InvalidJointFeedback(String),
    #[error("command batch must contain every axis in the selected command space exactly once")]
    IncompleteGroup,
    #[error("command sequence {received} is not newer than {previous}")]
    StaleSequence { received: u64, previous: u64 },
    #[error("unsafe command for {motor}: {violation}")]
    Unsafe {
        motor: MotorName,
        violation: SafetyViolation,
    },
    #[error("command was superseded before it could be applied")]
    Superseded,
    #[error("command expired before it could be applied")]
    Expired,
    #[error("group controller stopped")]
    ControllerStopped,
}

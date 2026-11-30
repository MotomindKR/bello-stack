use thiserror::Error;
use tonic::Code;

use crate::lease::LeaseStatus;
use crate::{CommandResult, EnumValue, GroupState};

#[derive(Debug, Error)]
#[non_exhaustive]
pub enum Error {
    #[error("hardware unavailable: {0}")]
    Unavailable(#[source] Box<dyn std::error::Error + Send + Sync>),
    #[error("hardware precondition failed: {0}")]
    PreconditionFailed(String),
    #[error("hardware request failed: {0}")]
    RequestFailed(#[source] Box<tonic::Status>),
    #[error("invalid client argument: {0}")]
    InvalidArgument(String),
    #[error("hardware server violated the client protocol: {0}")]
    Protocol(String),
    #[error("group lease is not active ({0:?})")]
    LeaseInactive(LeaseStatus),
    #[error("command request stream is closed")]
    CommandStreamClosed,
    #[error("command queue is full")]
    QueueFull,
    #[error("command sequence is exhausted")]
    SequenceExhausted,
    #[error("hardware inventory is inconsistent: {0}")]
    InvalidInventory(String),
    #[error("unknown motor group {0:?}")]
    UnknownGroup(String),
    #[error("unknown coordinate {coordinate:?} in motor group {group:?}")]
    UnknownCoordinate { group: String, coordinate: String },
    #[error("coordinate {coordinate:?} was assigned more than once in motor group {group:?}")]
    DuplicateCoordinate { group: String, coordinate: String },
    #[error("command frame for {group:?} is incomplete; missing coordinates: {missing:?}")]
    IncompleteFrame { group: String, missing: Vec<String> },
    #[error("command frame belongs to {actual:?}, not control group {expected:?}")]
    FrameGroupMismatch { expected: String, actual: String },
    #[error("invalid command target for coordinate {coordinate:?}: {detail}")]
    InvalidTarget { coordinate: String, detail: String },
    #[error("control session for {group:?} cannot {operation} while it is {state}")]
    InvalidSessionState {
        group: String,
        operation: &'static str,
        state: &'static str,
    },
    #[error("{operation} for motor group {group:?} returned {actual:?}, expected {expected:?}")]
    UnexpectedGroupState {
        group: String,
        operation: &'static str,
        expected: GroupState,
        actual: EnumValue<GroupState>,
    },
    #[error(
        "command {sequence} for motor group {group:?} was rejected as {result:?} in {state:?}: {detail}"
    )]
    RejectedCommand {
        group: String,
        sequence: u64,
        result: EnumValue<CommandResult>,
        detail: String,
        state: EnumValue<GroupState>,
    },
    #[error("command acknowledgement stream for motor group {0:?} closed")]
    AcknowledgementStreamClosed(String),
    #[error("timed out waiting for command acknowledgement from motor group {group:?}")]
    AcknowledgementTimeout { group: String },
    #[error("automatic lease renewal for motor group {group:?} failed: {detail}")]
    RenewalFailed { group: String, detail: String },
    #[error("control cleanup encountered errors: {0:?}")]
    CleanupFailed(Vec<String>),
    #[error("timed out waiting for complete hardware state")]
    StateFrameTimeout,
    #[error("camera frame stream failed: {0}")]
    CameraStream(#[source] Box<tonic::Status>),
    #[error("dynamic state for {kind} {name:?} is not available yet")]
    StateUnavailable { kind: &'static str, name: String },
}

impl Error {
    /// The RPC status code, when the failure has one.
    pub fn rpc_code(&self) -> Option<Code> {
        match self {
            Self::RequestFailed(status) | Self::CameraStream(status) => Some(status.code()),
            Self::PreconditionFailed(_) => Some(Code::FailedPrecondition),
            Self::Unavailable(source) => source.downcast_ref::<tonic::Status>().map(|s| s.code()),
            _ => None,
        }
    }
}

impl From<tonic::transport::Error> for Error {
    fn from(error: tonic::transport::Error) -> Self {
        Self::Unavailable(Box::new(error))
    }
}

impl From<tonic::Status> for Error {
    fn from(status: tonic::Status) -> Self {
        match status.code() {
            tonic::Code::FailedPrecondition => Self::PreconditionFailed(status.message().into()),
            _ if is_unavailable(&status) => Self::Unavailable(Box::new(status)),
            _ => Self::RequestFailed(Box::new(status)),
        }
    }
}

pub(crate) fn is_unavailable(status: &tonic::Status) -> bool {
    matches!(
        status.code(),
        Code::Unavailable | Code::Cancelled | Code::DeadlineExceeded | Code::Unknown
    )
}

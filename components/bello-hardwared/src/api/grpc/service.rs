use std::sync::Arc;
use std::time::Instant;

use tokio::sync::watch;
use tonic::{Request, Response, Status};

use super::{command_stream, conversion, hands, inventory, state_frame, telemetry_stream};
use crate::app::{Cameras, HardwareDaemon};
use crate::control::{GroupQueueError, LifecycleAction, Transition};
use crate::domain::{CommandBatch, GroupName, ImuName};
use crate::lease::LeaseError;
use bello_hardware_api::hardware_service_server::HardwareService;
use bello_hardware_api::*;

#[derive(Clone)]
pub struct HardwareGrpc {
    pub(super) daemon: Arc<HardwareDaemon>,
    cameras: Arc<Cameras>,
    shutdown: watch::Receiver<bool>,
}

impl HardwareGrpc {
    pub(crate) fn new(
        daemon: Arc<HardwareDaemon>,
        cameras: Arc<Cameras>,
        shutdown: watch::Receiver<bool>,
    ) -> Self {
        Self {
            daemon,
            cameras,
            shutdown,
        }
    }
}

#[tonic::async_trait]
impl HardwareService for HardwareGrpc {
    type WatchTelemetryStream = super::ResponseStream<WatchTelemetryResponse>;
    type StreamCommandsStream = super::ResponseStream<StreamCommandsResponse>;
    type StreamJointReferencesStream = super::ResponseStream<StreamCommandsResponse>;
    type WatchFramesStream = super::ResponseStream<WatchFramesResponse>;

    async fn list_hardware(
        &self,
        _: Request<ListHardwareRequest>,
    ) -> Result<Response<ListHardwareResponse>, Status> {
        Ok(Response::new(inventory::list(&self.daemon)))
    }

    async fn get_cameras(
        &self,
        _: Request<GetCamerasRequest>,
    ) -> Result<Response<GetCamerasResponse>, Status> {
        self.cameras.catalog().map(Response::new)
    }

    async fn watch_frames(
        &self,
        request: Request<WatchFramesRequest>,
    ) -> Result<Response<Self::WatchFramesStream>, Status> {
        self.cameras.watch_frames(request)
    }

    async fn get_hand_state(
        &self,
        request: Request<GetHandStateRequest>,
    ) -> Result<Response<GetHandStateResponse>, Status> {
        hands::get_hand_state(&self.daemon, &request.into_inner().name).map(Response::new)
    }

    async fn set_hand_positions(
        &self,
        request: Request<SetHandPositionsRequest>,
    ) -> Result<Response<SetHandPositionsResponse>, Status> {
        hands::set_hand_positions(&self.daemon, request.into_inner()).await?;
        Ok(Response::new(SetHandPositionsResponse {}))
    }

    async fn watch_telemetry(
        &self,
        request: Request<WatchTelemetryRequest>,
    ) -> Result<Response<Self::WatchTelemetryStream>, Status> {
        let request = request.into_inner();
        self.validate_telemetry_selectors(&request)?;
        Ok(Response::new(telemetry_stream::watch(
            self.daemon.clone(),
            request,
            self.shutdown.clone(),
        )))
    }

    async fn get_state_frame(
        &self,
        request: Request<GetStateFrameRequest>,
    ) -> Result<Response<GetStateFrameResponse>, Status> {
        let request = request.into_inner();
        self.validate_state_frame_selectors(&request)?;
        state_frame::get(&self.daemon, &request)
            .map(Response::new)
            .ok_or_else(|| {
                Status::failed_precondition("complete hardware state is not yet available")
            })
    }

    async fn acquire_lease(
        &self,
        request: Request<AcquireLeaseRequest>,
    ) -> Result<Response<AcquireLeaseResponse>, Status> {
        let request = request.into_inner();
        if request.client_name.trim().is_empty() {
            return Err(Status::invalid_argument("client_name must be non-empty"));
        }
        let group = GroupName::from(request.group);
        self.daemon
            .group(&group)
            .map_err(|error| Status::not_found(error.to_string()))?;
        let lease = self
            .daemon
            .acquire_lease(&group, &request.client_name, request.requested_duration_ms)
            .map_err(lease_status)?;
        let (group, token, expires_in_ms) = lease_fields(lease);
        Ok(Response::new(AcquireLeaseResponse {
            group,
            token,
            expires_in_ms,
        }))
    }

    async fn renew_lease(
        &self,
        request: Request<RenewLeaseRequest>,
    ) -> Result<Response<RenewLeaseResponse>, Status> {
        let request = request.into_inner();
        let token = conversion::lease_token(&request.token)?;
        let lease = self
            .daemon
            .renew_lease(token, request.requested_duration_ms)
            .map_err(lease_status)?;
        let (group, token, expires_in_ms) = lease_fields(lease);
        Ok(Response::new(RenewLeaseResponse {
            group,
            token,
            expires_in_ms,
        }))
    }

    async fn release_lease(
        &self,
        request: Request<ReleaseLeaseRequest>,
    ) -> Result<Response<ReleaseLeaseResponse>, Status> {
        let token = conversion::lease_token(&request.into_inner().token)?;
        let (_, transition) = self
            .daemon
            .release_lease(token)
            .await
            .map_err(operation_status)?;
        if !transition.ok {
            return Err(Status::failed_precondition(transition.message));
        }
        Ok(Response::new(ReleaseLeaseResponse {
            state: conversion::group_state(transition.to),
        }))
    }

    async fn enable_group(
        &self,
        request: Request<EnableGroupRequest>,
    ) -> Result<Response<EnableGroupResponse>, Status> {
        let request = request.into_inner();
        let transition = self
            .group_operation(
                &request.group,
                &request.lease_token,
                LifecycleAction::Enable,
            )
            .await?;
        Ok(Response::new(EnableGroupResponse::from(transition)))
    }

    async fn start_control(
        &self,
        request: Request<StartControlRequest>,
    ) -> Result<Response<StartControlResponse>, Status> {
        let batch = conversion::start_command_batch(request.into_inner())?;
        self.start_command_batch(batch).await
    }

    async fn start_joint_reference_control(
        &self,
        request: Request<StartJointReferenceControlRequest>,
    ) -> Result<Response<StartControlResponse>, Status> {
        let batch = conversion::start_joint_command_batch(request.into_inner())?;
        self.start_command_batch(batch).await
    }

    async fn stop_control(
        &self,
        request: Request<StopControlRequest>,
    ) -> Result<Response<StopControlResponse>, Status> {
        let request = request.into_inner();
        let transition = self
            .group_operation(&request.group, &request.lease_token, LifecycleAction::Stop)
            .await?;
        Ok(Response::new(StopControlResponse::from(transition)))
    }

    async fn disable_group(
        &self,
        request: Request<DisableGroupRequest>,
    ) -> Result<Response<DisableGroupResponse>, Status> {
        let request = request.into_inner();
        let transition = self
            .group_operation(
                &request.group,
                &request.lease_token,
                LifecycleAction::Disable,
            )
            .await?;
        Ok(Response::new(DisableGroupResponse::from(transition)))
    }

    async fn recover_group(
        &self,
        request: Request<RecoverGroupRequest>,
    ) -> Result<Response<RecoverGroupResponse>, Status> {
        let request = request.into_inner();
        let transition = self
            .group_operation(
                &request.group,
                &request.lease_token,
                LifecycleAction::Recover,
            )
            .await?;
        Ok(Response::new(RecoverGroupResponse::from(transition)))
    }

    async fn stream_commands(
        &self,
        request: Request<tonic::Streaming<StreamCommandsRequest>>,
    ) -> Result<Response<Self::StreamCommandsStream>, Status> {
        Ok(Response::new(command_stream::open(
            self.daemon.clone(),
            request.into_inner(),
            self.shutdown.clone(),
            conversion::command_batch,
        )))
    }

    async fn stream_joint_references(
        &self,
        request: Request<tonic::Streaming<StreamJointReferencesRequest>>,
    ) -> Result<Response<Self::StreamJointReferencesStream>, Status> {
        Ok(Response::new(command_stream::open(
            self.daemon.clone(),
            request.into_inner(),
            self.shutdown.clone(),
            conversion::joint_command_batch,
        )))
    }
}

impl HardwareGrpc {
    async fn start_command_batch(
        &self,
        batch: CommandBatch,
    ) -> Result<Response<StartControlResponse>, Status> {
        let transition = self
            .daemon
            .start_control(batch)
            .await
            .map_err(operation_status)?;
        if !transition.ok {
            return Err(Status::failed_precondition(transition.message));
        }
        Ok(Response::new(StartControlResponse::from(transition)))
    }

    async fn group_operation(
        &self,
        group_name: &str,
        lease_token: &str,
        action: LifecycleAction,
    ) -> Result<Transition, Status> {
        let group_name = GroupName::from(group_name);
        let lease_token = conversion::lease_token(lease_token)?;
        self.daemon
            .group(&group_name)
            .map_err(|error| Status::not_found(error.to_string()))?;
        self.daemon
            .group_operation(&group_name, lease_token, action)
            .await
            .map_err(operation_status)
            .and_then(|transition| {
                if transition.ok {
                    Ok(transition)
                } else {
                    Err(Status::failed_precondition(transition.message))
                }
            })
    }

    fn validate_telemetry_selectors(&self, request: &WatchTelemetryRequest) -> Result<(), Status> {
        if !request.include_power_boards && !request.power_boards.is_empty() {
            return Err(Status::invalid_argument(
                "power board selectors require include_power_boards=true",
            ));
        }
        for board in &request.power_boards {
            if board.trim().is_empty()
                || self
                    .daemon
                    .topology
                    .power_boards()
                    .all(|(name, _)| name.as_str() != board)
            {
                return Err(Status::invalid_argument(format!(
                    "unknown telemetry power board {board:?}"
                )));
            }
        }
        for group in &request.groups {
            if group.trim().is_empty() {
                return Err(Status::invalid_argument(
                    "telemetry group selectors must be non-empty",
                ));
            }
            let group = GroupName::from(group.as_str());
            if self
                .daemon
                .topology
                .groups()
                .all(|(name, _)| name != &group)
            {
                return Err(Status::invalid_argument(format!(
                    "unknown telemetry group {group}"
                )));
            }
        }
        if !request.include_imu && !request.imus.is_empty() {
            return Err(Status::invalid_argument(
                "imu selectors require include_imu=true",
            ));
        }
        for imu in &request.imus {
            if imu.trim().is_empty() {
                return Err(Status::invalid_argument(
                    "telemetry IMU selectors must be non-empty",
                ));
            }
            let imu = ImuName::from(imu.as_str());
            if self.daemon.topology.imus().all(|(name, _)| name != &imu) {
                return Err(Status::invalid_argument(format!(
                    "unknown telemetry IMU {imu}"
                )));
            }
        }
        Ok(())
    }

    fn validate_state_frame_selectors(&self, request: &GetStateFrameRequest) -> Result<(), Status> {
        if has_duplicates(&request.groups) {
            return Err(Status::invalid_argument(
                "state frame group selectors must be unique",
            ));
        }
        if request.exclude_imus && !request.imus.is_empty() {
            return Err(Status::invalid_argument(
                "exclude_imus requires an empty IMU selection",
            ));
        }
        if has_duplicates(&request.imus) {
            return Err(Status::invalid_argument(
                "state frame IMU selectors must be unique",
            ));
        }
        self.validate_telemetry_selectors(&WatchTelemetryRequest {
            groups: request.groups.clone(),
            include_motors: true,
            include_imu: true,
            include_health: false,
            imus: request.imus.clone(),
            include_command_policy_events: false,
            include_power_boards: false,
            power_boards: Vec::new(),
        })
    }
}

fn has_duplicates(values: &[String]) -> bool {
    let mut seen = std::collections::HashSet::with_capacity(values.len());
    values.iter().any(|value| !seen.insert(value))
}

pub(super) fn lease_status(error: LeaseError) -> Status {
    let message = error.to_string();
    match error {
        LeaseError::AlreadyHeld { .. } => Status::failed_precondition(message),
        LeaseError::Unavailable => Status::unavailable(message),
        LeaseError::NoLease(_)
        | LeaseError::UnknownToken
        | LeaseError::WrongOwner
        | LeaseError::Expired => Status::permission_denied(message),
    }
}

fn operation_status(error: anyhow::Error) -> Status {
    if let Some(error) = error.downcast_ref::<LeaseError>() {
        return lease_status(error.clone());
    }
    if let Some(error) = error.downcast_ref::<GroupQueueError>() {
        return match error {
            GroupQueueError::Stopped | GroupQueueError::Disconnected => {
                Status::unavailable(error.to_string())
            }
            GroupQueueError::Full => Status::resource_exhausted(error.to_string()),
        };
    }
    if error
        .downcast_ref::<tokio::sync::oneshot::error::RecvError>()
        .is_some()
    {
        return Status::unavailable("group controller stopped before replying");
    }
    Status::internal(error.to_string())
}

fn lease_fields(lease: crate::lease::Lease) -> (String, String, u64) {
    let expires_in_ms = lease
        .expires
        .saturating_duration_since(Instant::now())
        .as_millis() as u64;
    (
        lease.group.to_string(),
        lease.token.to_string(),
        expires_in_ms,
    )
}

macro_rules! impl_transition_response {
    ($($response:ty),+ $(,)?) => {
        $(
            impl From<Transition> for $response {
                fn from(transition: Transition) -> Self {
                    Self {
                        state: conversion::group_state(transition.to),
                    }
                }
            }
        )+
    };
}

impl_transition_response!(
    EnableGroupResponse,
    StartControlResponse,
    StopControlResponse,
    DisableGroupResponse,
    RecoverGroupResponse,
);

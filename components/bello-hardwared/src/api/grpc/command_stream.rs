use std::sync::Arc;

use tokio::sync::watch;
use tonic::Status;

use super::{ResponseStream, conversion};
use crate::app::HardwareDaemon;
use crate::domain::GroupName;
use bello_hardware_api::{
    CommandResult, StreamCommandsRequest, StreamCommandsResponse, stream_commands_request::Payload,
};

pub(super) fn check_layout(
    daemon: &HardwareDaemon,
    group: &GroupName,
    fingerprint: &[u8],
) -> Result<(), Status> {
    let spec = daemon
        .topology
        .group(group)
        .map_err(|error| Status::not_found(error.to_string()))?;
    if fingerprint != spec.layout_fingerprint {
        return Err(Status::failed_precondition(
            "group layout fingerprint mismatch",
        ));
    }
    Ok(())
}

pub fn open(
    daemon: Arc<HardwareDaemon>,
    mut input: tonic::Streaming<StreamCommandsRequest>,
    mut shutdown: watch::Receiver<bool>,
) -> ResponseStream<StreamCommandsResponse> {
    Box::pin(async_stream::try_stream! {
        let mut binding = None;
        loop {
            let request = tokio::select! {
                biased;
                changed = shutdown.changed() => {
                    if changed.is_err() || *shutdown.borrow() {
                        break;
                    }
                    continue;
                }
                request = input.message() => request,
            }?;
            let Some(request) = request else {
                if binding.is_none() {
                    Err(Status::invalid_argument("command stream closed before binding"))?;
                }
                break;
            };
            match (request.payload, &binding) {
                (Some(Payload::Bind(bind)), None) => {
                    let group = GroupName::from(bind.group);
                    check_layout(&daemon, &group, &bind.layout_fingerprint)?;
                    let token = conversion::lease_token(&bind.lease_token)?;
                    daemon.verify_command_lease(&group, token).map_err(super::service::lease_status)?;
                    binding = Some((group, token));
                }
                (Some(Payload::Frame(frame)), Some((group, token))) => {
                    let sequence = frame.sequence;
                    let batch = conversion::command_batch(group.clone(), *token, sequence, frame.valid_for_ms, frame.targets);
                    let (result, detail) = match daemon.submit_command(batch).await {
                        Ok(()) => (CommandResult::Accepted as i32, "accepted".to_owned()),
                        Err(error) => (conversion::command_result(&error), error.to_string()),
                    };
                    let state = conversion::group_state(daemon.groups[group].snapshot.read().state);
                    yield StreamCommandsResponse { sequence, result, detail, state };
                }
                _ => Err(Status::invalid_argument("expected one stream binding followed by ordered frames"))?,
            }
        }
    })
}

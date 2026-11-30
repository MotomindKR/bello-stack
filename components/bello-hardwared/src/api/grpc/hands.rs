use std::time::Duration;

use bello_hardware_api as api;
use tonic::Status;

use super::{conversion, service};
use crate::app::HardwareDaemon;
use crate::hardware::hand::HandSample;
use crate::lease::LeaseError;

pub(super) fn get_hand_state(
    daemon: &HardwareDaemon,
    name: &str,
) -> Result<api::GetHandStateResponse, Status> {
    let state = daemon.hand_state(name).ok_or_else(|| unknown(name))?;
    let sample = |sample: HandSample| api::HandSample {
        values: sample.values.to_vec(),
        received_monotonic_ns: daemon.telemetry.monotonic_ns_at(sample.received),
        stale: !sample.fresh,
    };
    Ok(api::GetHandStateResponse {
        positions: state.positions.map(sample),
        faults: state.faults.map(sample),
        captured_monotonic_ns: daemon.telemetry.monotonic_ns_at(state.captured),
    })
}

pub(super) async fn set_hand_positions(
    daemon: &HardwareDaemon,
    req: api::SetHandPositionsRequest,
) -> Result<(), Status> {
    let positions = req
        .positions
        .try_into()
        .map_err(|_| Status::invalid_argument("expected six O6 axis positions"))?;
    if !(1..=250).contains(&req.valid_for_ms) {
        return Err(Status::invalid_argument(
            "valid_for_ms must be between 1 and 250",
        ));
    }
    if !daemon
        .topology
        .hands
        .iter()
        .any(|hand| hand.name == req.name)
    {
        return Err(unknown(&req.name));
    }
    let token = conversion::lease_token(&req.lease_token)?;
    daemon
        .set_hand_positions(
            &req.name,
            token,
            positions,
            Duration::from_millis(req.valid_for_ms.into()),
        )
        .await
        .map_err(|err| match err.downcast_ref::<LeaseError>() {
            Some(lease) => service::lease_status(lease.clone()),
            None => Status::failed_precondition(err.to_string()),
        })
}

fn unknown(name: &str) -> Status {
    Status::not_found(format!("unknown hand {name}"))
}

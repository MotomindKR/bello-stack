use std::time::Duration;

use bello_hardware_api::{self as api, hand_service_server::HandService};
use tonic::{Request, Response, Status};

use super::{HardwareGrpc, conversion, service};
use crate::hardware::hand::HandSample;
use crate::lease::LeaseError;

#[tonic::async_trait]
impl HandService for HardwareGrpc {
    async fn get_hand_state(
        &self,
        request: Request<api::GetHandStateRequest>,
    ) -> Result<Response<api::GetHandStateResponse>, Status> {
        let name = request.into_inner().name;
        let state = self
            .daemon
            .hand_state(&name)
            .ok_or_else(|| unknown(&name))?;
        let sample = |sample: HandSample| api::HandSample {
            values: sample.values.to_vec(),
            received_monotonic_ns: self.daemon.telemetry.monotonic_ns_at(sample.received),
            stale: !sample.fresh,
        };
        Ok(Response::new(api::GetHandStateResponse {
            positions: state.positions.map(sample),
            faults: state.faults.map(sample),
            captured_monotonic_ns: self.daemon.telemetry.monotonic_ns_at(state.captured),
        }))
    }

    async fn set_hand_positions(
        &self,
        request: Request<api::SetHandPositionsRequest>,
    ) -> Result<Response<api::SetHandPositionsResponse>, Status> {
        let req = request.into_inner();
        let positions = req
            .positions
            .try_into()
            .map_err(|_| Status::invalid_argument("expected six O6 axis positions"))?;
        if !(1..=250).contains(&req.valid_for_ms) {
            return Err(Status::invalid_argument(
                "valid_for_ms must be between 1 and 250",
            ));
        }
        if !self
            .daemon
            .topology
            .hands
            .iter()
            .any(|hand| hand.name == req.name)
        {
            return Err(unknown(&req.name));
        }
        let token = conversion::lease_token(&req.lease_token)?;
        self.daemon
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
            })?;
        Ok(Response::new(api::SetHandPositionsResponse {}))
    }
}

fn unknown(name: &str) -> Status {
    Status::not_found(format!("unknown hand {name}"))
}

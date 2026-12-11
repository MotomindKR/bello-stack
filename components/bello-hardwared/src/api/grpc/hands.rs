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
    configured(daemon, name)?;
    let state = daemon
        .hand_state(name)
        .ok_or_else(|| Status::failed_precondition("hand disabled"))?;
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
    configured(daemon, &req.name)?;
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

fn configured(daemon: &HardwareDaemon, name: &str) -> Result<(), Status> {
    if daemon.topology.hands.iter().any(|hand| hand.name == name) {
        Ok(())
    } else {
        Err(Status::not_found(format!("unknown hand {name}")))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{BusTransportConfig, Config, ResolvedTopology};

    #[test]
    fn disabled_hand_state_is_a_failed_precondition() {
        let mut config = Config::load_raw(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/config/milly-7dof-dual-o6-sim.yaml"
        ))
        .unwrap();
        for (port, bus) in (23220..).step_by(2).zip(&mut config.buses) {
            bus.transport = BusTransportConfig::Sim(bello_sim_can::SimBus {
                daemon_port: port,
                simulator_port: port + 1,
            });
        }
        let directory = tempfile::tempdir().unwrap();
        let daemon = HardwareDaemon::start(
            ResolvedTopology::resolve(config).unwrap(),
            crate::telemetry::Telemetry::new(64),
            directory.path().into(),
        )
        .unwrap();
        let code = |name| get_hand_state(&daemon, name).unwrap_err().code();
        assert_eq!(code("left"), tonic::Code::FailedPrecondition);
        assert_eq!(code("missing"), tonic::Code::NotFound);
        daemon.shutdown();
    }
}

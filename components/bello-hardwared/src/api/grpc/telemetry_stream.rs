use std::sync::Arc;

use tokio::sync::broadcast::error::{RecvError, TryRecvError};
use tokio::sync::{broadcast, watch};

use super::{ResponseStream, conversion};
use crate::app::HardwareDaemon;
use crate::domain::{ComponentHealth, DeviceStatus, TelemetryEvent, TelemetryPayload};
use bello_hardware_api::{WatchTelemetryRequest, WatchTelemetryResponse};

pub fn watch(
    daemon: Arc<HardwareDaemon>,
    filter: WatchTelemetryRequest,
    mut shutdown: watch::Receiver<bool>,
) -> ResponseStream<WatchTelemetryResponse> {
    let mut source = daemon.telemetry.subscribe();
    let encode = move |event: TelemetryEvent, daemon: &HardwareDaemon| {
        let topology = &daemon.topology;
        let id = match &event.payload {
            TelemetryPayload::Motor(value) => topology.motor(&value.motor)?.motor_id,
            TelemetryPayload::CommandPolicy(value) => topology.motor(&value.motor)?.motor_id,
            TelemetryPayload::Group(value) => topology.group(&value.group)?.group_id,
            _ => 0,
        };
        anyhow::Ok(conversion::telemetry_event(
            id,
            event,
            daemon.telemetry.monotonic_ns(),
        ))
    };
    Box::pin(async_stream::stream! {
        let mut draining = false;
        loop {
            let event = match next_event(&mut source, &mut shutdown, &mut draining).await {
                Ok(event) if selected(&filter, &event.payload) => event,
                Ok(_) => continue,
                Err(TryRecvError::Lagged(dropped)) => subscriber_lagged(&daemon, dropped),
                Err(TryRecvError::Empty | TryRecvError::Closed) => break,
            };
            yield encode(event, &daemon).map_err(|err| tonic::Status::internal(err.to_string()));
        }
    })
}

async fn next_event(
    source: &mut broadcast::Receiver<TelemetryEvent>,
    shutdown: &mut watch::Receiver<bool>,
    draining: &mut bool,
) -> Result<TelemetryEvent, TryRecvError> {
    while !*draining {
        tokio::select! {
            biased;
            changed = shutdown.changed() => *draining = changed.is_err() || *shutdown.borrow(),
            event = source.recv() => return event.map_err(|error| match error {
                RecvError::Closed => TryRecvError::Closed,
                RecvError::Lagged(dropped) => TryRecvError::Lagged(dropped),
            }),
        }
    }
    source.try_recv()
}

fn selected(filter: &WatchTelemetryRequest, payload: &TelemetryPayload) -> bool {
    match payload {
        TelemetryPayload::Motor(value) => {
            filter.include_motors && selects(&filter.groups, value.group.as_str())
        }
        TelemetryPayload::Imu(value) => {
            filter.include_imu && selects(&filter.imus, value.imu.as_str())
        }
        TelemetryPayload::Group(value) => {
            filter.include_groups && selects(&filter.groups, value.group.as_str())
        }
        TelemetryPayload::CommandPolicy(value) => {
            filter.include_command_policy_events && selects(&filter.groups, value.group.as_str())
        }
        TelemetryPayload::Health(_) => filter.include_health,
        TelemetryPayload::PowerBoard(value) => {
            filter.include_power_boards && selects(&filter.power_boards, value.name.as_str())
        }
    }
}

fn selects(selectors: &[String], name: &str) -> bool {
    selectors.is_empty() || selectors.iter().any(|selector| selector == name)
}

fn subscriber_lagged(daemon: &HardwareDaemon, dropped: u64) -> TelemetryEvent {
    daemon
        .telemetry
        .event(TelemetryPayload::Health(ComponentHealth {
            component: "grpc_telemetry".into(),
            status: DeviceStatus {
                state: crate::domain::DeviceState::Degraded,
                detail: format!("subscriber lagged; dropped {dropped} events"),
                transition_count: 0,
            },
            dropped_events: dropped,
        }))
}

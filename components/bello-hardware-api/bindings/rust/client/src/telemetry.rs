use std::time::Duration;

use bello_hardware_api::{
    WatchTelemetryRequest, WatchTelemetryResponse, watch_telemetry_response::Payload,
};

use crate::error::is_unavailable;
use crate::{Error, Robot, TelemetryEvent};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TelemetryKind {
    Motor,
    Group,
    Imu,
    Health,
    CommandPolicy,
    PowerBoard,
}

/// Empty device lists select every device of that category. By default all event kinds are selected.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TelemetryOptions {
    pub kinds: Vec<TelemetryKind>,
    pub groups: Vec<String>,
    pub imus: Vec<String>,
    pub power_boards: Vec<String>,
    pub reconnect: Option<Duration>,
}

impl Default for TelemetryOptions {
    fn default() -> Self {
        use TelemetryKind::*;
        Self {
            kinds: vec![Motor, Group, Imu, Health, CommandPolicy, PowerBoard],
            groups: Vec::new(),
            imus: Vec::new(),
            power_boards: Vec::new(),
            reconnect: Some(Duration::from_millis(200)),
        }
    }
}

/// Drop the stream to cancel the subscription.
pub struct TelemetryStream {
    pub(crate) robot: Robot,
    request: WatchTelemetryRequest,
    include_groups: bool,
    reconnect: Option<Duration>,
    timeout: Option<Duration>,
    stream: Option<tonic::Streaming<WatchTelemetryResponse>>,
}

impl Robot {
    pub async fn watch_telemetry(
        &self,
        options: TelemetryOptions,
    ) -> Result<TelemetryStream, Error> {
        TelemetryStream::open(self, options, None).await
    }
}

impl TelemetryStream {
    pub fn robot(&self) -> &Robot {
        &self.robot
    }

    pub(crate) async fn open(
        robot: &Robot,
        options: TelemetryOptions,
        timeout: Option<Duration>,
    ) -> Result<Self, Error> {
        if options.reconnect == Some(Duration::ZERO) {
            return Err(Error::InvalidArgument(
                "telemetry reconnect delay must be positive".into(),
            ));
        }
        let include_groups = options.kinds.contains(&TelemetryKind::Group);
        let request = WatchTelemetryRequest {
            inventory_fingerprint: Vec::new(),
            groups: options.groups,
            imus: options.imus,
            power_boards: options.power_boards,
            include_motors: options.kinds.contains(&TelemetryKind::Motor),
            include_imu: options.kinds.contains(&TelemetryKind::Imu),
            include_health: options.kinds.contains(&TelemetryKind::Health),
            include_command_policy_events: options.kinds.contains(&TelemetryKind::CommandPolicy),
            include_power_boards: options.kinds.contains(&TelemetryKind::PowerBoard),
        };
        let mut subscription = Self {
            robot: robot.clone(),
            request,
            include_groups,
            reconnect: options.reconnect,
            timeout,
            stream: None,
        };
        match subscription.subscribe().await {
            Err(Error::Unavailable(_)) if subscription.reconnect.is_some() => Ok(subscription),
            result => result.map(|()| subscription),
        }
    }

    async fn subscribe(&mut self) -> Result<(), Error> {
        self.robot.refresh_inventory().await?;
        self.request.inventory_fingerprint = self.robot.inventory.fingerprint.to_vec();
        let mut request = tonic::Request::new(self.request.clone());
        if let Some(timeout) = self.timeout {
            request.set_timeout(timeout);
        }
        self.stream = Some(
            self.robot
                .reads
                .client
                .clone()
                .watch_telemetry(request)
                .await?
                .into_inner(),
        );
        Ok(())
    }

    /// Return the next event. Normal shutdown returns `None`. A successful reconnection
    /// yields `Reconnected` before the first event on the new subscription.
    pub async fn next(&mut self) -> Result<Option<TelemetryEvent>, Error> {
        loop {
            if let Some(stream) = &mut self.stream {
                match stream.message().await {
                    Ok(Some(message)) => {
                        // WatchTelemetry always includes selected groups' lifecycle events.
                        if !self.include_groups
                            && matches!(message.payload, Some(Payload::Group(_)))
                        {
                            continue;
                        }
                        return TelemetryEvent::decode(&self.robot, message).map(Some);
                    }
                    Ok(None) => return Ok(None),
                    Err(error) if self.reconnect.is_some() && is_unavailable(error.code()) => {
                        self.stream = None;
                    }
                    Err(error) => return Err(error.into()),
                }
            } else if let Some(delay) = self.reconnect {
                tokio::time::sleep(delay).await;
                match self.subscribe().await {
                    Ok(()) => return Ok(Some(TelemetryEvent::Reconnected)),
                    Err(Error::Unavailable(_)) => continue,
                    Err(error) => {
                        self.reconnect = None;
                        return Err(error);
                    }
                }
            } else {
                return Ok(None);
            }
        }
    }
}

use std::time::Duration;

use crate::unary::UnaryClient;
use bello_hardware_api::motor_configuration_service_client::MotorConfigurationServiceClient;
use bello_hardware_api::{
    CancelMotorConfigurationRequest, CommitMotorConfigurationRequest, GetMotorConfigurationRequest,
    PrepareMotorConfigurationRequest,
};
use tonic::transport::Channel;

use crate::{Error, Robot};

pub use bello_hardware_api::{
    GetMotorConfigurationResponse as MotorConfigurationStatus, MotorConfigurationKind,
    MotorConfigurationPhase,
};

#[derive(Clone, Debug)]
pub struct Maintenance {
    client: UnaryClient<MotorConfigurationServiceClient<Channel>>,
}

impl Robot {
    pub fn maintenance(&self) -> Maintenance {
        self.maintenance.clone()
    }
}

impl Maintenance {
    pub(crate) fn new(channel: Channel, timeout: Duration) -> Self {
        Self {
            client: UnaryClient::new(MotorConfigurationServiceClient::new(channel), timeout),
        }
    }

    /// Prepares a stopped motor for maintenance and returns the daemon's operation ID.
    pub async fn prepare(
        &self,
        motor: &str,
        kind: MotorConfigurationKind,
    ) -> Result<String, Error> {
        let response = self
            .client
            .call(
                PrepareMotorConfigurationRequest {
                    motor: motor.to_owned(),
                    kind: kind.into(),
                },
                MotorConfigurationServiceClient::prepare_motor_configuration,
            )
            .await?;
        if response.id.is_empty() {
            return Err(Error::Protocol("missing motor configuration ID".into()));
        }
        Ok(response.id)
    }

    /// Reads the operation phase and review details, including after reconnecting.
    pub async fn status(&self, id: &str) -> Result<MotorConfigurationStatus, Error> {
        let status = self
            .client
            .call(
                GetMotorConfigurationRequest { id: id.to_owned() },
                MotorConfigurationServiceClient::get_motor_configuration,
            )
            .await?;
        if status.id != id {
            return Err(Error::Protocol(format!(
                "expected maintenance operation {id:?}, received {:?}",
                status.id
            )));
        }
        Ok(status)
    }

    /// Starts the prepared write. Poll status with the same ID to learn its outcome.
    pub async fn commit(&self, id: &str) -> Result<(), Error> {
        self.client
            .call(
                CommitMotorConfigurationRequest { id: id.to_owned() },
                MotorConfigurationServiceClient::commit_motor_configuration,
            )
            .await?;
        Ok(())
    }

    pub async fn cancel(&self, id: &str) -> Result<(), Error> {
        self.client
            .call(
                CancelMotorConfigurationRequest { id: id.to_owned() },
                MotorConfigurationServiceClient::cancel_motor_configuration,
            )
            .await?;
        Ok(())
    }
}

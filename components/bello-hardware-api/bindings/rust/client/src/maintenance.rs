use std::time::Duration;

use bello_hardware_api::motor_configuration_service_client::MotorConfigurationServiceClient;
use bello_hardware_api::{
    CancelMotorConfigurationRequest, CommitMotorConfigurationRequest, GetMotorConfigurationRequest,
    PrepareMotorConfigurationRequest,
};
use tonic::transport::Channel;
use tonic::{Request, Response, Status};

use crate::{Error, Robot};

pub use bello_hardware_api::{
    GetMotorConfigurationResponse as MotorConfigurationStatus, MotorConfigurationKind,
    MotorConfigurationPhase,
};

#[derive(Clone, Debug)]
pub struct Maintenance {
    client: MotorConfigurationServiceClient<Channel>,
    timeout: Duration,
}

impl Robot {
    pub fn maintenance(&self) -> Maintenance {
        self.maintenance.clone()
    }
}

impl Maintenance {
    pub(crate) fn new(channel: Channel, timeout: Duration) -> Self {
        Self {
            client: MotorConfigurationServiceClient::new(channel),
            timeout,
        }
    }

    async fn call<M, R>(
        &self,
        message: M,
        send: impl AsyncFnOnce(
            &mut MotorConfigurationServiceClient<Channel>,
            Request<M>,
        ) -> Result<Response<R>, Status>,
    ) -> Result<R, Error> {
        let mut request = Request::new(message);
        request.set_timeout(self.timeout);
        let mut client = self.client.clone();
        tokio::select! {
            // Tonic can report a local transport timeout as CANCELLED at the same instant.
            biased;
            _ = tokio::time::sleep(self.timeout) => Err(Status::deadline_exceeded("maintenance request timed out").into()),
            reply = send(&mut client, request) => Ok(reply?.into_inner()),
        }
    }

    /// Prepares a stopped motor for maintenance and returns the daemon's operation ID.
    pub async fn prepare(
        &self,
        motor: &str,
        kind: MotorConfigurationKind,
    ) -> Result<String, Error> {
        let response = self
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
        self.call(
            CommitMotorConfigurationRequest { id: id.to_owned() },
            MotorConfigurationServiceClient::commit_motor_configuration,
        )
        .await?;
        Ok(())
    }

    pub async fn cancel(&self, id: &str) -> Result<(), Error> {
        self.call(
            CancelMotorConfigurationRequest { id: id.to_owned() },
            MotorConfigurationServiceClient::cancel_motor_configuration,
        )
        .await?;
        Ok(())
    }
}

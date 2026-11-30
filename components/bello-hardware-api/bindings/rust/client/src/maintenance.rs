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
    client: MotorConfigurationServiceClient<Channel>,
}

impl Robot {
    pub fn maintenance(&self) -> Maintenance {
        Maintenance {
            client: self.motor_configuration.clone(),
        }
    }
}

impl Maintenance {
    /// Prepares a stopped motor for maintenance and returns the daemon's operation ID.
    pub async fn prepare(
        &self,
        motor: &str,
        kind: MotorConfigurationKind,
    ) -> Result<String, Error> {
        let response = self
            .client
            .clone()
            .prepare_motor_configuration(PrepareMotorConfigurationRequest {
                motor: motor.to_owned(),
                kind: kind.into(),
            })
            .await?
            .into_inner();
        if response.id.is_empty() {
            return Err(Error::Protocol("missing motor configuration ID".into()));
        }
        Ok(response.id)
    }

    /// Reads the operation phase and review details, including after reconnecting.
    pub async fn status(&self, id: &str) -> Result<MotorConfigurationStatus, Error> {
        let status = self
            .client
            .clone()
            .get_motor_configuration(GetMotorConfigurationRequest { id: id.to_owned() })
            .await?
            .into_inner();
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
            .clone()
            .commit_motor_configuration(CommitMotorConfigurationRequest { id: id.to_owned() })
            .await?;
        Ok(())
    }

    pub async fn cancel(&self, id: &str) -> Result<(), Error> {
        self.client
            .clone()
            .cancel_motor_configuration(CancelMotorConfigurationRequest { id: id.to_owned() })
            .await?;
        Ok(())
    }
}

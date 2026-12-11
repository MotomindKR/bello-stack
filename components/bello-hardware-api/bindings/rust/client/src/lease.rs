use std::fmt;
use std::time::{Duration, Instant};

use bello_hardware_api::hardware_service_client::HardwareServiceClient;
use bello_hardware_api::{
    AcquireLeaseRequest, DisableGroupRequest, EnableGroupRequest, GroupState, MotorTarget,
    RecoverGroupRequest, ReleaseLeaseRequest, RenewLeaseRequest, StartControlRequest,
    StopControlRequest,
};
use tokio::sync::watch;
use tonic::Code;
use tonic::transport::Channel;

use crate::unary::UnaryClient;
use crate::{EnumValue, Error};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LeaseStatus {
    Active,
    Released,
    Expired,
    Lost,
}

pub(crate) enum Transition {
    Enable,
    Start {
        valid_for_ms: u64,
        targets: Vec<MotorTarget>,
    },
    Damp,
    Disable,
    Recover,
}

#[derive(Clone, Debug)]
pub(crate) struct LeaseHealth {
    pub(crate) status: LeaseStatus,
    pub(crate) expires_at: Instant,
    pub(crate) renewal_failure: Option<String>,
}

pub(crate) struct GroupLease {
    pub(crate) rpc: UnaryClient<HardwareServiceClient<Channel>>,
    pub(crate) group: String,
    pub(crate) token: String,
    pub(crate) fingerprint: [u8; 32],
    pub(crate) health: watch::Sender<LeaseHealth>,
    requested_duration_ms: u64,
}

impl GroupLease {
    pub(crate) async fn acquire(
        rpc: UnaryClient<HardwareServiceClient<Channel>>,
        group: &str,
        fingerprint: [u8; 32],
        owner: &str,
        requested_duration_ms: u64,
    ) -> Result<Self, Error> {
        let request_started = Instant::now();
        let response = rpc
            .call(
                AcquireLeaseRequest {
                    group: group.into(),
                    client_name: owner.into(),
                    requested_duration_ms,
                },
                HardwareServiceClient::acquire_lease,
            )
            .await?;
        if response.group != group {
            return Err(Error::Protocol(format!(
                "lease response group {:?} does not match requested group {:?}",
                response.group, group
            )));
        }
        if response.token.is_empty() {
            return Err(Error::Protocol(
                "lease response contains an empty token".into(),
            ));
        }
        let expires_at = conservative_deadline(request_started, response.expires_in_ms)?;
        let (health, _) = watch::channel(LeaseHealth {
            status: LeaseStatus::Active,
            expires_at,
            renewal_failure: None,
        });
        Ok(Self {
            rpc,
            group: response.group,
            token: response.token,
            fingerprint,
            health,
            requested_duration_ms,
        })
    }

    pub(crate) async fn transition(&self, transition: Transition) -> Result<(), Error> {
        if matches!(transition, Transition::Enable | Transition::Start { .. }) {
            active_health(&self.health)?;
        } else {
            ensure_owned(&self.health)?;
        }
        let rpc = &self.rpc;
        let group = self.group.clone();
        let lease_token = self.token.clone();
        let layout_fingerprint = self.fingerprint.to_vec();
        let (operation, expected, reply) = match transition {
            Transition::Enable => {
                let request = EnableGroupRequest {
                    layout_fingerprint,
                    group,
                    lease_token,
                };
                let reply = rpc.call(request, HardwareServiceClient::enable_group).await;
                ("enable", GroupState::Damped, reply.map(|r| r.state))
            }
            Transition::Start {
                valid_for_ms,
                targets,
            } => {
                let request = StartControlRequest {
                    layout_fingerprint,
                    group,
                    lease_token,
                    valid_for_ms,
                    targets,
                };
                let reply = rpc
                    .call(request, HardwareServiceClient::start_control)
                    .await;
                ("start", GroupState::Running, reply.map(|r| r.state))
            }
            Transition::Damp => {
                let request = StopControlRequest { group, lease_token };
                let reply = rpc.call(request, HardwareServiceClient::stop_control).await;
                ("damp", GroupState::Damped, reply.map(|r| r.state))
            }
            Transition::Disable => {
                let request = DisableGroupRequest { group, lease_token };
                let reply = rpc
                    .call(request, HardwareServiceClient::disable_group)
                    .await;
                ("disable", GroupState::Idle, reply.map(|r| r.state))
            }
            Transition::Recover => {
                let request = RecoverGroupRequest { group, lease_token };
                let reply = rpc
                    .call(request, HardwareServiceClient::recover_group)
                    .await;
                ("recover", GroupState::Idle, reply.map(|r| r.state))
            }
        };
        let state = reply.map_err(|error| self.rpc_error(error))?;
        if state != expected as i32 {
            return Err(Error::UnexpectedGroupState {
                group: self.group.clone(),
                operation,
                expected,
                actual: EnumValue::from_raw(state),
            });
        }
        Ok(())
    }

    pub(crate) async fn release(&self) -> Result<EnumValue<GroupState>, Error> {
        ensure_owned(&self.health)?;
        let response = match self
            .rpc
            .call(
                ReleaseLeaseRequest {
                    token: self.token.clone(),
                },
                HardwareServiceClient::release_lease,
            )
            .await
        {
            Ok(response) => response,
            Err(error) => {
                mark_lease_lost(&self.health);
                return Err(error);
            }
        };
        self.health
            .send_modify(|health| health.status = LeaseStatus::Released);
        Ok(EnumValue::from_raw(response.state))
    }

    fn rpc_error(&self, error: Error) -> Error {
        if error.rpc_code() == Some(Code::PermissionDenied) {
            mark_lease_lost(&self.health);
        }
        error
    }

    pub(crate) fn remaining(&self) -> Duration {
        current_health(&self.health)
            .expires_at
            .saturating_duration_since(Instant::now())
    }

    pub(crate) async fn renew(&self) -> Result<(), Error> {
        ensure_owned(&self.health)?;
        let request_started = Instant::now();
        let response = self
            .rpc
            .call(
                RenewLeaseRequest {
                    token: self.token.clone(),
                    requested_duration_ms: self.requested_duration_ms,
                },
                HardwareServiceClient::renew_lease,
            )
            .await
            .map_err(|error| self.rpc_error(error))?;
        if response.group != self.group {
            return Err(Error::Protocol(format!(
                "renew response group {:?} does not match lease group {:?}",
                response.group, self.group
            )));
        }
        if response.token != self.token {
            return Err(Error::Protocol(
                "renew response changed the lease token".into(),
            ));
        }
        let renewed = conservative_deadline(request_started, response.expires_in_ms)?;
        self.health.send_if_modified(|health| {
            if matches!(health.status, LeaseStatus::Active | LeaseStatus::Expired) {
                health.status = LeaseStatus::Active;
                health.expires_at = renewed;
                true
            } else {
                false
            }
        });
        active_health(&self.health)?;
        Ok(())
    }
}

impl fmt::Debug for GroupLease {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("GroupLease")
            .field("group", &self.group)
            .field("token", &"<redacted>")
            .field("health", &current_health(&self.health))
            .finish()
    }
}

fn current_health(sender: &watch::Sender<LeaseHealth>) -> LeaseHealth {
    let health = sender.borrow().clone();
    if health.status == LeaseStatus::Active && Instant::now() >= health.expires_at {
        sender.send_if_modified(|current| {
            if current.status == LeaseStatus::Active && Instant::now() >= current.expires_at {
                current.status = LeaseStatus::Expired;
                true
            } else {
                false
            }
        });
        sender.borrow().clone()
    } else {
        health
    }
}

pub(crate) fn check_renewal(sender: &watch::Sender<LeaseHealth>, group: &str) -> Result<(), Error> {
    match &sender.borrow().renewal_failure {
        Some(detail) => Err(Error::RenewalFailed {
            group: group.into(),
            detail: detail.clone(),
        }),
        None => Ok(()),
    }
}

pub(crate) fn active_health(sender: &watch::Sender<LeaseHealth>) -> Result<LeaseHealth, Error> {
    let health = current_health(sender);
    if health.status == LeaseStatus::Active {
        Ok(health)
    } else {
        Err(Error::LeaseInactive(health.status))
    }
}

pub(crate) fn ensure_owned(sender: &watch::Sender<LeaseHealth>) -> Result<(), Error> {
    let status = current_health(sender).status;
    if matches!(status, LeaseStatus::Active | LeaseStatus::Expired) {
        Ok(())
    } else {
        Err(Error::LeaseInactive(status))
    }
}

pub(crate) fn mark_lease_lost(sender: &watch::Sender<LeaseHealth>) {
    sender.send_if_modified(|health| {
        if matches!(health.status, LeaseStatus::Active | LeaseStatus::Expired) {
            health.status = LeaseStatus::Lost;
            true
        } else {
            false
        }
    });
}

fn conservative_deadline(request_started: Instant, expires_in_ms: u64) -> Result<Instant, Error> {
    if expires_in_ms == 0 {
        return Err(Error::Protocol(
            "lease response contains a zero remaining duration".into(),
        ));
    }
    request_started
        .checked_add(Duration::from_millis(expires_in_ms))
        .ok_or_else(|| Error::Protocol("lease deadline exceeds local Instant range".into()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zero_server_lease_duration_is_a_protocol_error() {
        assert!(matches!(
            conservative_deadline(Instant::now(), 0),
            Err(Error::Protocol(_))
        ));
    }
}

use std::fmt;
use std::sync::Arc;
use std::time::Duration;

use bello_hardware_api::hardware_service_client::HardwareServiceClient;
use bello_hardware_api::{OrderedCommandFrame, SetHandPositionsRequest};
use tokio::sync::watch;
use tokio::task::JoinHandle;

use crate::command::{CommandReceipt, CommandStream};
use crate::duration::{check_rpc_deadline, requested_milliseconds};
use crate::lease::{active_health, ensure_owned};
use crate::unary::UnaryClient;
use crate::{CommandFrame, EnumValue, Error, GroupLease, GroupState, MotorGroup};

#[derive(Clone, Debug)]
pub struct ControlOptions {
    owner: String,
    expected_layout: Option<[u8; 32]>,
    lease_duration: Option<Duration>,
    command_validity: Option<Duration>,
    max_pending: usize,
    acknowledgement_timeout: Duration,
    task_shutdown_timeout: Duration,
    rpc_timeout: Duration,
}

impl ControlOptions {
    pub fn new(owner: impl Into<String>) -> Self {
        Self {
            owner: owner.into(),
            expected_layout: None,
            lease_duration: None,
            command_validity: None,
            max_pending: 1,
            acknowledgement_timeout: Duration::from_secs(1),
            task_shutdown_timeout: Duration::from_secs(1),
            rpc_timeout: Duration::from_secs(5),
        }
    }

    /// Require the fingerprint saved with a policy before acquiring its control lease.
    pub fn expected_layout(mut self, fingerprint: [u8; 32]) -> Self {
        self.expected_layout = Some(fingerprint);
        self
    }

    pub fn lease_duration(mut self, duration: Duration) -> Self {
        self.lease_duration = Some(duration);
        self
    }

    pub fn command_validity(mut self, duration: Duration) -> Self {
        self.command_validity = Some(duration);
        self
    }

    /// Bound on submitted commands whose acknowledgements have not arrived.
    pub fn max_pending(mut self, count: usize) -> Self {
        self.max_pending = count;
        self
    }

    pub fn acknowledgement_timeout(mut self, timeout: Duration) -> Self {
        self.acknowledgement_timeout = timeout;
        self
    }

    pub fn task_shutdown_timeout(mut self, timeout: Duration) -> Self {
        self.task_shutdown_timeout = timeout;
        self
    }

    /// Sets the deadline for each lease, lifecycle, and hand-position RPC (five seconds by
    /// default). The command stream has no deadline.
    pub fn rpc_timeout(mut self, timeout: Duration) -> Self {
        self.rpc_timeout = timeout;
        self
    }

    fn validate(&self) -> Result<(), Error> {
        if !(1..=tokio::sync::Semaphore::MAX_PERMITS).contains(&self.max_pending) {
            return Err(Error::InvalidArgument(
                "max_pending exceeds the command queue bounds".into(),
            ));
        }
        if self.acknowledgement_timeout.is_zero() {
            return Err(Error::InvalidArgument(
                "acknowledgement timeout must be positive".into(),
            ));
        }
        if self.task_shutdown_timeout.is_zero() {
            return Err(Error::InvalidArgument(
                "task shutdown timeout must be positive".into(),
            ));
        }
        check_rpc_deadline("RPC", self.rpc_timeout)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ControlState {
    Ready,
    Damped,
    Running,
    Uncertain,
}

impl ControlState {
    fn description(self) -> &'static str {
        match self {
            Self::Ready => "ready",
            Self::Damped => "damped",
            Self::Running => "running",
            Self::Uncertain => "uncertain",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum RenewalStatus {
    Running,
    Failed(String),
}

/// Exclusive, automatically renewed control authority for one motor group.
///
/// Dropping an unreleased session inside a Tokio runtime releases its lease in the background.
/// Outside a runtime, the lease stays held until it expires.
pub struct ControlSession {
    group: MotorGroup,
    options: ControlOptions,
    lease: Arc<GroupLease>,
    command_stream: Option<CommandStream>,
    state: ControlState,
    next_sequence: Option<u64>,
    valid_for_ms: u64,
    renewal_cancel: watch::Sender<bool>,
    renewal_status: watch::Receiver<RenewalStatus>,
    renewal_task: Option<JoinHandle<()>>,
}

impl<T: Into<String>> From<T> for ControlOptions {
    fn from(owner: T) -> Self {
        Self::new(owner)
    }
}

impl MotorGroup {
    /// Acquires the group's lease and starts automatic renewal.
    pub async fn acquire_control(
        &self,
        options: impl Into<ControlOptions>,
    ) -> Result<ControlSession, Error> {
        let options = options.into();
        options.validate()?;
        if options
            .expected_layout
            .is_some_and(|expected| expected != self.layout_fingerprint())
        {
            return Err(Error::InvalidArgument(format!(
                "unexpected layout fingerprint for group {:?}",
                self.name()
            )));
        }
        let valid_for_ms = requested_milliseconds(options.command_validity, "command validity")?;
        let requested_duration_ms =
            requested_milliseconds(options.lease_duration, "lease duration")?;
        let lease = Arc::new(
            GroupLease::acquire(
                UnaryClient::new(self.robot.hardware.clone(), options.rpc_timeout),
                self.name(),
                self.layout_fingerprint(),
                &options.owner,
                requested_duration_ms,
            )
            .await?,
        );
        let (renewal_cancel, cancel_receiver) = watch::channel(false);
        let (renewal_status_sender, renewal_status) = watch::channel(RenewalStatus::Running);
        let renewal_task = tokio::spawn(renewal_loop(
            Arc::clone(&lease),
            cancel_receiver,
            renewal_status_sender,
        ));
        Ok(ControlSession {
            group: self.clone(),
            options,
            lease,
            command_stream: None,
            state: ControlState::Ready,
            next_sequence: Some(1),
            valid_for_ms,
            renewal_cancel,
            renewal_status,
            renewal_task: Some(renewal_task),
        })
    }
}

impl ControlSession {
    pub fn group(&self) -> &MotorGroup {
        &self.group
    }

    pub fn session_state(&self) -> ControlState {
        if self.state == ControlState::Running {
            self.command_stream
                .as_ref()
                .map_or(ControlState::Uncertain, CommandStream::state)
        } else {
            self.state
        }
    }

    /// Enables or confirms damping. A newly acquired session starts in `Ready`.
    pub async fn enable(&mut self) -> Result<(), Error> {
        self.require_state(ControlState::Ready, "enable")?;
        self.check_renewal()?;
        self.state = ControlState::Uncertain;
        self.lease.enable().await?;
        self.state = ControlState::Damped;
        Ok(())
    }

    /// Starts control from `Damped`. The daemon applies the initial frame atomically with start.
    /// If the start RPC fails or the command stream becomes uncertain during start, the SDK
    /// attempts to return the group to damping.
    pub async fn start(&mut self, initial: CommandFrame) -> Result<(), Error> {
        self.require_state(ControlState::Damped, "start")?;
        let initial = initial.into_commands(&self.group)?;
        self.check_renewal()?;
        self.state = ControlState::Damped;
        self.command_stream.take();
        let stream = CommandStream::open(
            &self.lease,
            self.options.max_pending,
            self.renewal_status.clone(),
        )
        .await?;
        self.state = ControlState::Uncertain;
        let result = self
            .lease
            .start(self.valid_for_ms, initial)
            .await
            .and_then(|()| {
                self.check_renewal()?;
                if stream.state() != ControlState::Running {
                    return Err(Error::CommandStreamClosed);
                }
                Ok(())
            });
        if let Err(primary) = result {
            drop(stream);
            return match self.damp().await {
                Ok(()) => Err(primary),
                Err(cleanup) => Err(Error::CleanupFailed(vec![
                    primary.to_string(),
                    format!("start rollback: {cleanup}"),
                ])),
            };
        }
        self.command_stream = Some(stream);
        self.state = ControlState::Running;
        Ok(())
    }

    /// Sends one O6 position target in inventory axis order using the running group's lease.
    pub async fn set_hand_positions(
        &self,
        name: &str,
        positions: [u8; 6],
        valid_for: Duration,
    ) -> Result<(), Error> {
        self.require_state(ControlState::Running, "set hand positions")?;
        self.check_renewal()?;
        active_health(&self.lease.health)?;
        let milliseconds = requested_milliseconds(Some(valid_for), "hand command validity")?;
        let valid_for_ms = u32::try_from(milliseconds)
            .map_err(|_| Error::InvalidArgument("hand command validity is too large".into()))?;
        self.lease
            .rpc
            .call(
                SetHandPositionsRequest {
                    name: name.into(),
                    lease_token: self.lease.token.clone(),
                    positions: positions.into(),
                    valid_for_ms,
                },
                HardwareServiceClient::set_hand_positions,
            )
            .await?;
        Ok(())
    }

    /// Queues a frame immediately while running or returns `QueueFull`.
    /// Await the receipt to observe the daemon's acknowledgement.
    pub fn submit(&mut self, frame: CommandFrame) -> Result<CommandReceipt, Error> {
        self.require_state(ControlState::Running, "submit a command")?;
        self.check_renewal()?;
        active_health(&self.lease.health)?;
        let sequence = self.next_sequence.ok_or(Error::SequenceExhausted)?;
        let commands = frame.into_commands(&self.group)?;
        let request = OrderedCommandFrame {
            sequence,
            valid_for_ms: self.valid_for_ms,
            targets: commands,
        };
        let receipt = self
            .command_stream
            .as_ref()
            .ok_or(Error::CommandStreamClosed)?
            .submit(request, self.options.acknowledgement_timeout)?;
        self.next_sequence = sequence.checked_add(1);
        Ok(receipt)
    }

    /// Stops control and leaves the group damped under the current lease.
    pub async fn damp(&mut self) -> Result<(), Error> {
        self.command_stream.take();
        self.state = ControlState::Uncertain;
        self.lease.damp().await?;
        self.state = ControlState::Damped;
        Ok(())
    }

    /// Disables the group and returns the session to `Ready` under the current lease.
    pub async fn disable(&mut self) -> Result<(), Error> {
        self.command_stream.take();
        self.state = ControlState::Uncertain;
        self.lease.disable().await?;
        self.state = ControlState::Ready;
        Ok(())
    }

    /// Recovers a faulted group and returns the session to `Ready`.
    pub async fn recover(&mut self) -> Result<(), Error> {
        self.command_stream.take();
        self.state = ControlState::Uncertain;
        self.check_renewal()?;
        self.lease.recover().await?;
        self.state = ControlState::Ready;
        Ok(())
    }

    /// Releases the lease and ends the session.
    /// The daemon damps a running group on release and preserves Idle, Damped, or Fault.
    pub async fn release(mut self) -> Result<(), Error> {
        self.command_stream.take();
        let _ = self.renewal_cancel.send(true);
        let actual = release_after_renewal(
            Arc::clone(&self.lease),
            self.renewal_task.take(),
            self.options.task_shutdown_timeout,
        )
        .await?;
        if matches!(
            actual,
            EnumValue::Known(GroupState::Idle | GroupState::Damped | GroupState::Fault)
        ) {
            Ok(())
        } else {
            Err(Error::UnexpectedGroupState {
                group: self.group.name().into(),
                operation: "release",
                expected: GroupState::Damped,
                actual,
            })
        }
    }

    fn check_renewal(&self) -> Result<(), Error> {
        match self.renewal_status.borrow().clone() {
            RenewalStatus::Running if self.renewal_status.has_changed().is_ok() => Ok(()),
            RenewalStatus::Running => Err(Error::RenewalFailed {
                group: self.group.name().into(),
                detail: "renewal task stopped unexpectedly".into(),
            }),
            RenewalStatus::Failed(detail) => Err(Error::RenewalFailed {
                group: self.group.name().into(),
                detail,
            }),
        }
    }

    fn require_state(&self, expected: ControlState, operation: &'static str) -> Result<(), Error> {
        if self.session_state() == expected {
            Ok(())
        } else {
            Err(self.invalid_state(operation))
        }
    }

    fn invalid_state(&self, operation: &'static str) -> Error {
        Error::InvalidSessionState {
            group: self.group.name().into(),
            operation,
            state: self.session_state().description(),
        }
    }
}

impl fmt::Debug for ControlSession {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("ControlSession")
            .field("group", &self.group.name())
            .field("state", &self.session_state())
            .field("lease", &self.lease)
            .finish_non_exhaustive()
    }
}

impl Drop for ControlSession {
    fn drop(&mut self) {
        let _ = self.renewal_cancel.send(true);
        self.command_stream.take();
        let renewal = self.renewal_task.take();
        match tokio::runtime::Handle::try_current() {
            Ok(runtime) if ensure_owned(&self.lease.health).is_ok() => {
                runtime.spawn(release_after_renewal(
                    Arc::clone(&self.lease),
                    renewal,
                    self.options.task_shutdown_timeout,
                ));
            }
            _ => {
                if let Some(task) = renewal {
                    task.abort();
                }
            }
        }
    }
}

async fn release_after_renewal(
    lease: Arc<GroupLease>,
    renewal: Option<JoinHandle<()>>,
    shutdown_timeout: Duration,
) -> Result<EnumValue<GroupState>, Error> {
    if let Some(mut task) = renewal
        && tokio::time::timeout(shutdown_timeout, &mut task)
            .await
            .is_err()
    {
        task.abort();
        let _ = task.await;
    }
    lease.release().await
}

async fn renewal_loop(
    lease: Arc<GroupLease>,
    mut cancel: watch::Receiver<bool>,
    status: watch::Sender<RenewalStatus>,
) {
    loop {
        let wait = (lease.remaining() / 2).max(Duration::from_millis(1));
        tokio::select! {
            changed = cancel.changed() => {
                if changed.is_err() || *cancel.borrow() {
                    return;
                }
            }
            _ = tokio::time::sleep(wait) => {}
        }
        if let Err(error) = lease.renew().await {
            status.send_replace(RenewalStatus::Failed(error.to_string()));
            return;
        }
    }
}

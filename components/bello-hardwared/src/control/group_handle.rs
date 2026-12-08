use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::SyncSender;
use std::time::Instant;

use parking_lot::{Mutex, RwLock};
use thiserror::Error;
use tokio::sync::oneshot;

use crate::domain::{CommandBatch, CommandError, CommandTargets};

use super::fsm::{GroupCause, GroupState, Transition};

#[derive(Clone, Debug, Default)]
pub struct GroupSnapshot {
    pub state: GroupState,
    pub cause: GroupCause,
    pub detail: String,
    pub(crate) joint_control: bool,
    pub command_count: u64,
    pub control_tick: u64,
    pub jitter_us: i64,
    pub updated: Option<Instant>,
}

pub(crate) enum LifecycleAction {
    Enable,
    Start {
        batch: CommandBatch,
        submitted_at: Instant,
    },
    Stop,
    Disable,
    Recover,
}

#[derive(Clone, Copy, Debug, Error)]
pub(crate) enum GroupQueueError {
    #[error("group controller stopped")]
    Stopped,
    #[error("group controller operation queue is full")]
    Full,
    #[error("group controller operation queue is disconnected")]
    Disconnected,
}

pub(super) enum LifecycleRequest {
    Configuration {
        to: GroupState,
        detail: String,
        reply: oneshot::Sender<Transition>,
    },
    Operation {
        action: LifecycleAction,
        lease_generation: u64,
        stop_revision: u64,
        reply: oneshot::Sender<Transition>,
    },
}

pub(super) struct CommandSubmission {
    pub batch: CommandBatch,
    pub lease_generation: u64,
    pub submitted_at: Instant,
    pub reply: oneshot::Sender<Result<(), CommandError>>,
}

#[derive(Clone)]
pub struct GroupHandle {
    pub(super) lifecycle_tx: SyncSender<LifecycleRequest>,
    pub(super) wake_tx: SyncSender<()>,
    pub(super) command_mailbox: Arc<Mutex<Option<CommandSubmission>>>,
    pub(super) lease_lost: Arc<AtomicBool>,
    pub(super) emergency_pending: Arc<AtomicBool>,
    pub(super) lease_generation: Arc<AtomicU64>,
    pub(super) hand_epoch: Arc<AtomicU64>,
    pub(super) stop_revision: Arc<AtomicU64>,
    pub(super) lease_loss_waiters: Arc<Mutex<Vec<oneshot::Sender<Transition>>>>,
    pub(super) shutdown: Arc<AtomicBool>,
    pub snapshot: Arc<RwLock<GroupSnapshot>>,
}

/// Odd epochs admit targets during a single running session.
pub(super) fn close_hand_session(epoch: &AtomicU64) {
    epoch.update(Ordering::AcqRel, Ordering::Acquire, |old| {
        (old | 1).wrapping_add(1)
    });
}

impl GroupHandle {
    fn interrupt_hand_commands(&self) {
        self.stop_revision.fetch_add(1, Ordering::AcqRel);
        close_hand_session(&self.hand_epoch);
    }

    pub(crate) fn hand_session(&self) -> anyhow::Result<(Arc<AtomicU64>, u64)> {
        let epoch = self.hand_epoch.load(Ordering::Acquire);
        anyhow::ensure!(epoch % 2 == 1, "arm group is not running");
        Ok((self.hand_epoch.clone(), epoch))
    }

    pub(crate) fn request_shutdown(&self) {
        self.interrupt_hand_commands();
        self.shutdown.store(true, Ordering::Release);
        if let Some(pending) = self.command_mailbox.lock().take() {
            let _ = pending.reply.send(Err(CommandError::ControllerStopped));
        }
        let _ = self.wake_tx.try_send(());
    }

    #[cfg(test)]
    pub(crate) fn lease_generation_for_test(&self) -> u64 {
        self.lease_generation.load(Ordering::Acquire)
    }

    pub(crate) fn request_emergency_damping(&self) {
        self.interrupt_hand_commands();
        self.lease_generation.store(0, Ordering::Release);
        self.emergency_pending.store(true, Ordering::Release);
        let _ = self.wake_tx.try_send(());
    }

    pub(crate) fn emergency_pending(&self) -> bool {
        self.emergency_pending.load(Ordering::Acquire)
    }

    pub(crate) fn configure(&self, to: GroupState, detail: &str) -> anyhow::Result<()> {
        let (reply, result) = oneshot::channel();
        self.lifecycle_tx
            .send(LifecycleRequest::Configuration {
                to,
                detail: detail.into(),
                reply,
            })
            .map_err(|_| GroupQueueError::Stopped)?;
        let _ = self.wake_tx.try_send(());
        let result = result.blocking_recv()?;
        anyhow::ensure!(result.ok, "{}", result.message);
        Ok(())
    }

    pub(crate) fn activate_lease(&self, generation: u64) {
        self.lease_generation.store(generation, Ordering::Release);
    }

    pub(crate) fn enqueue_lifecycle(
        &self,
        action: LifecycleAction,
        lease_generation: u64,
    ) -> Result<oneshot::Receiver<Transition>, GroupQueueError> {
        if self.shutdown.load(Ordering::Acquire) {
            return Err(GroupQueueError::Stopped);
        }
        let ends_control = matches!(action, LifecycleAction::Stop | LifecycleAction::Disable);
        let (reply, receiver) = oneshot::channel();
        self.lifecycle_tx
            .try_send(LifecycleRequest::Operation {
                action,
                stop_revision: self.stop_revision.load(Ordering::Acquire),
                lease_generation,
                reply,
            })
            .map_err(|error| match error {
                std::sync::mpsc::TrySendError::Full(_) => GroupQueueError::Full,
                std::sync::mpsc::TrySendError::Disconnected(_) => GroupQueueError::Disconnected,
            })?;
        if ends_control {
            self.interrupt_hand_commands();
        }
        let _ = self.wake_tx.try_send(());
        Ok(receiver)
    }

    pub(crate) fn invalidate_lease(&self) -> oneshot::Receiver<Transition> {
        self.interrupt_hand_commands();
        let (reply, receiver) = oneshot::channel();
        let mut waiters = self.lease_loss_waiters.lock();
        if self.shutdown.load(Ordering::Acquire) {
            drop(waiters);
            let snapshot = self.snapshot.read();
            let _ = reply.send(Transition {
                ok: false,
                to: snapshot.state,
                message: "group controller stopped".into(),
            });
            return receiver;
        }
        waiters.push(reply);
        self.lease_generation.store(0, Ordering::Release);
        self.lease_lost.store(true, Ordering::Release);
        drop(waiters);
        let _ = self.wake_tx.try_send(());
        receiver
    }

    pub(crate) fn expire_lease(&self) {
        self.interrupt_hand_commands();
        self.lease_generation.store(0, Ordering::Release);
        self.lease_lost.store(true, Ordering::Release);
        let _ = self.wake_tx.try_send(());
    }

    pub(crate) fn enqueue_command(
        &self,
        batch: CommandBatch,
        lease_generation: u64,
        submitted_at: Instant,
    ) -> Result<oneshot::Receiver<Result<(), CommandError>>, CommandError> {
        let (reply, receiver) = oneshot::channel();
        let mut mailbox = self.command_mailbox.lock();
        if self.shutdown.load(Ordering::Acquire) {
            return Err(CommandError::ControllerStopped);
        }
        {
            let session = self.snapshot.read();
            if session.state == GroupState::Running
                && session.joint_control != matches!(batch.commands, CommandTargets::Joints { .. })
            {
                return Err(CommandError::WrongCommandSpace);
            }
        }
        if let Some(previous) = mailbox.replace(CommandSubmission {
            batch,
            lease_generation,
            submitted_at,
            reply,
        }) {
            let _ = previous.reply.send(Err(CommandError::Superseded));
        }
        drop(mailbox);
        let _ = self.wake_tx.try_send(());
        Ok(receiver)
    }
}

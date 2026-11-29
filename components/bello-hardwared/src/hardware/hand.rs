use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Weak};
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{Result, anyhow, ensure};
use crossbeam_channel::{Receiver, RecvTimeoutError};
use parking_lot::{Mutex, RwLock};
use tokio::sync::oneshot;

use crate::config::{FaultCause, HandMode, HandSpec, O6_REPLY_TIMEOUT, O6_TX_PERIOD};
use crate::domain::{BusName, GroupName};

use super::can::{BusHandle, BusManager, ReceivedStandardFrame, StandardFrame, StandardWindow};

const POSITION: u8 = 0x01;
const FAULT: u8 = 0x35;
// A position/fault cycle can include a target. Allow two reply timeouts, a dispatch
// and spacing period for each of three writes, and one period of scheduling slack.
const MAX_SAMPLE_AGE: Duration = O6_REPLY_TIMEOUT
    .saturating_mul(2)
    .saturating_add(O6_TX_PERIOD.saturating_mul(7));
const WORKER_PERIOD: Duration = Duration::from_millis(5);

#[derive(Clone, Copy)]
pub(crate) struct HandSample {
    pub(crate) values: [u8; 6],
    pub(crate) received: Instant,
    pub(crate) fresh: bool,
}

pub(crate) struct HandState {
    pub(crate) captured: Instant,
    pub(crate) positions: Option<HandSample>,
    pub(crate) faults: Option<HandSample>,
}

#[derive(Clone, Copy)]
struct Reading {
    values: [u8; 6],
    received: Instant,
    window: StandardWindow,
}

impl Reading {
    fn sample(self, now: Instant, window: Option<StandardWindow>) -> HandSample {
        HandSample {
            values: self.values,
            received: self.received,
            fresh: window == Some(self.window) && now - self.received < MAX_SAMPLE_AGE,
        }
    }
}

#[derive(Default)]
struct Readings {
    interrupted: Option<HandFault>,
    positions: Option<Reading>,
    faults: Option<Reading>,
}

#[derive(Clone, Copy, Debug, thiserror::Error)]
pub(crate) enum HandFault {
    #[error("hand feedback is missing or stale")]
    Stale,
    #[error("hand CAN feedback was interrupted")]
    Communication,
    #[error("hand reported axis faults {0:?}")]
    Reported([u8; 6]),
}

impl HandFault {
    pub(crate) fn cause(self) -> FaultCause {
        match self {
            Self::Stale => FaultCause::StaleFeedback,
            Self::Communication => FaultCause::Communication,
            Self::Reported(_) => FaultCause::ReportedMotorFault,
        }
    }
}

struct Target {
    positions: [u8; 6],
    sequence: u64,
    window: StandardWindow,
    expires: Instant,
    session: Arc<AtomicU64>,
    generation: u64,
    caller: Weak<()>,
    reply: oneshot::Sender<Result<()>>,
}

pub(crate) struct HandHandle {
    pub(crate) spec: HandSpec,
    bus: BusHandle,
    readings: RwLock<Readings>,
    pending: Mutex<Option<Target>>,
    latest: AtomicU64,
}

impl HandHandle {
    pub(crate) fn state(&self) -> HandState {
        let readings = self.readings.read();
        let window = self.bus.standard_window(self.spec.can_id);
        let captured = Instant::now();
        HandState {
            captured,
            positions: readings.positions.map(|r| r.sample(captured, window)),
            faults: readings.faults.map(|r| r.sample(captured, window)),
        }
    }

    fn healthy_until(&self, window: StandardWindow) -> Result<Instant, HandFault> {
        let readings = self.readings.read();
        let (Some(positions), Some(faults)) = (readings.positions, readings.faults) else {
            return Err(HandFault::Stale);
        };
        if positions.window != window || faults.window != window {
            return Err(HandFault::Communication);
        }
        let expires = positions.received.min(faults.received) + MAX_SAMPLE_AGE;
        if Instant::now() >= expires {
            return Err(HandFault::Stale);
        }
        if faults.values != [0; 6] {
            return Err(HandFault::Reported(faults.values));
        }
        if let Some(fault) = readings.interrupted {
            return Err(fault);
        }
        Ok(expires)
    }

    pub(crate) fn arm_control_feedback(&self) -> Result<(), HandFault> {
        self.readings.write().interrupted = None;
        self.check_control_feedback()
    }

    pub(crate) fn check_control_feedback(&self) -> Result<(), HandFault> {
        let window = self
            .bus
            .standard_window(self.spec.can_id)
            .ok_or(HandFault::Communication)?;
        self.healthy_until(window).map(|_| ())
    }

    pub(crate) fn submit(
        &self,
        positions: [u8; 6],
        expires: Instant,
        session: Arc<AtomicU64>,
        generation: u64,
        caller: Weak<()>,
    ) -> Result<oneshot::Receiver<Result<()>>> {
        ensure!(
            self.spec.mode == HandMode::Control,
            "hand motion is disabled"
        );
        let window = self
            .bus
            .standard_window(self.spec.can_id)
            .ok_or_else(|| anyhow!("hand bus is unavailable"))?;
        self.healthy_until(window)?;
        let (reply, receiver) = oneshot::channel();
        let mut pending = self.pending.lock();
        let sequence = self.latest.fetch_add(1, Ordering::AcqRel).wrapping_add(1);
        let target = Target {
            positions,
            sequence,
            window,
            expires,
            session,
            generation,
            caller,
            reply,
        };
        if let Some(previous) = pending.replace(target) {
            let _ = previous
                .reply
                .send(Err(anyhow!("superseded by a newer hand target")));
        }
        Ok(receiver)
    }
}

struct PollRequest {
    register: u8,
    started: Instant,
    deadline: Instant,
    window: StandardWindow,
}

struct Poller {
    hand: Arc<HandHandle>,
    next_tx: Instant,
    next_register: u8,
    target_slot: bool,
    request: Option<PollRequest>,
}

impl Poller {
    fn receive(&mut self, packet: ReceivedStandardFrame) {
        let Some(request) = &self.request else {
            return;
        };
        let data = packet.frame.data();
        if data.len() != 7
            || data[0] != request.register
            || packet.window != request.window
            || packet.received < request.started
            || packet.received > request.deadline
        {
            return;
        }
        let reading = Reading {
            values: data[1..].try_into().unwrap(),
            received: packet.received,
            window: request.window,
        };
        let mut readings = self.hand.readings.write();
        let previous = match request.register {
            POSITION => readings.positions.replace(reading),
            FAULT => readings.faults.replace(reading),
            _ => unreachable!(),
        };
        let interruption = if request.register == FAULT && reading.values != [0; 6] {
            Some(HandFault::Reported(reading.values))
        } else {
            previous.and_then(|old| {
                if old.window != reading.window {
                    Some(HandFault::Communication)
                } else if reading.received - old.received >= MAX_SAMPLE_AGE {
                    Some(HandFault::Stale)
                } else {
                    None
                }
            })
        };
        readings.interrupted = readings.interrupted.or(interruption);
        self.request = None;
    }

    fn tick(&mut self) {
        let now = Instant::now();
        if now < self.next_tx || self.request.as_ref().is_some_and(|req| now < req.deadline) {
            return;
        }
        self.request = None;
        self.next_tx = now + O6_TX_PERIOD;
        let Some(window) = self.hand.bus.standard_window(self.hand.spec.can_id) else {
            return;
        };
        if self.target_slot {
            self.target_slot = false;
            let pending = self.hand.pending.lock().take();
            if let Some(target) = pending {
                let result = self.send_target(&target, window);
                if result.is_err() {
                    self.next_tx = Instant::now() + O6_TX_PERIOD;
                }
                let _ = target.reply.send(result);
                return;
            }
        }
        let register = self.next_register;
        self.next_register = if register == POSITION {
            FAULT
        } else {
            POSITION
        };
        self.target_slot = register == FAULT;
        let frame = StandardFrame::new(self.hand.spec.can_id, &[register]).unwrap();
        if let Ok((started, completed)) =
            self.hand
                .bus
                .send_standard(window, frame, self.next_tx, || true)
        {
            self.request = Some(PollRequest {
                register,
                started,
                deadline: completed + O6_REPLY_TIMEOUT,
                window,
            });
            self.next_tx = completed + O6_TX_PERIOD;
        } else {
            self.next_tx = Instant::now() + O6_REPLY_TIMEOUT;
        }
    }

    fn send_target(&mut self, target: &Target, window: StandardWindow) -> Result<()> {
        ensure!(
            target.window == window,
            "hand CAN feedback changed before transmission"
        );
        let expires = target
            .expires
            .min(self.hand.healthy_until(window)?)
            .min(self.next_tx);
        ensure!(Instant::now() < expires, "hand target expired");
        let mut payload = [POSITION; 7];
        payload[1..].copy_from_slice(&target.positions);
        let frame = StandardFrame::new(self.hand.spec.can_id, &payload).unwrap();
        let session = target.session.clone();
        let generation = target.generation;
        let caller = target.caller.clone();
        let hand = self.hand.clone();
        let sequence = target.sequence;
        let (_, completed) = self
            .hand
            .bus
            .send_standard(window, frame, expires, move || {
                caller.strong_count() != 0
                    && hand.latest.load(Ordering::Acquire) == sequence
                    && session.load(Ordering::Acquire) == generation
            })?;
        self.next_tx = completed + O6_TX_PERIOD;
        Ok(())
    }
}

#[derive(Default)]
pub(crate) struct Hands {
    pub(crate) handles: HashMap<String, Arc<HandHandle>>,
    shutdown: Arc<AtomicBool>,
    worker: Option<thread::JoinHandle<()>>,
}

impl Hands {
    pub(crate) fn start(specs: &[HandSpec], buses: &BusManager) -> Result<Self> {
        let mut hands = Self::default();

        let mut pollers = HashMap::new();
        for spec in specs.iter().filter(|s| s.mode != HandMode::Disabled) {
            let hand = Arc::new(HandHandle {
                spec: spec.clone(),
                bus: buses.handle(&spec.bus)?,
                readings: RwLock::default(),
                pending: Mutex::default(),
                latest: AtomicU64::default(),
            });
            hands.handles.insert(spec.name.clone(), hand.clone());
            pollers.insert(
                (spec.bus.clone(), spec.can_id),
                Poller {
                    hand,
                    next_tx: Instant::now(),
                    next_register: POSITION,
                    target_slot: false,
                    request: None,
                },
            );
        }
        if pollers.is_empty() {
            return Ok(hands);
        }
        let shutdown = hands.shutdown.clone();
        let rx = buses.standard_frames();
        hands.worker = Some(
            thread::Builder::new()
                .name("linker-o6".into())
                .spawn(move || Self::poll(pollers, rx, shutdown))?,
        );
        Ok(hands)
    }

    fn poll(
        mut pollers: HashMap<(BusName, u16), Poller>,
        rx: Receiver<ReceivedStandardFrame>,
        shutdown: Arc<AtomicBool>,
    ) {
        while !shutdown.load(Ordering::Acquire) {
            match rx.recv_timeout(WORKER_PERIOD) {
                Ok(frame) => {
                    for frame in std::iter::once(frame).chain(rx.try_iter().take(64)) {
                        if let Some(poller) =
                            pollers.get_mut(&(frame.bus.clone(), frame.frame.id()))
                        {
                            poller.receive(frame);
                        }
                    }
                }
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => break,
            }
            for poller in pollers.values_mut() {
                poller.tick();
            }
        }
    }

    pub(crate) fn request_shutdown(&self) {
        self.shutdown.store(true, Ordering::Release);
    }

    pub(crate) fn controlled_by(&self, group: &GroupName) -> Vec<Arc<HandHandle>> {
        self.handles
            .values()
            .filter(|hand| hand.spec.mode == HandMode::Control && &hand.spec.group == group)
            .cloned()
            .collect()
    }
}

impl Drop for Hands {
    fn drop(&mut self) {
        self.request_shutdown();
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

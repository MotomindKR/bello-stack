use std::collections::{HashMap, VecDeque};
use std::sync::Arc;
use std::time::{Duration, Instant};

use anyhow::{Result, anyhow, bail};
use crossbeam_channel::{Sender, bounded};
use parking_lot::{Condvar, Mutex};
use robstride_protocol::Frame;

use super::{CanFrame, ReceivedFrame, ReceivedStandardFrame, StandardFrame};
use crate::domain::BusName;

const RECEIVE_CAPACITY: usize = 4096;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct BusGeneration(u64);

impl BusGeneration {
    pub(super) const INITIAL: Self = Self(0);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct FeedbackWindow {
    since: Option<Instant>,
    generation: BusGeneration,
}

impl FeedbackWindow {
    pub(crate) const INITIAL: Self = Self {
        since: None,
        generation: BusGeneration::INITIAL,
    };

    pub(crate) fn accepts(self, received: Instant) -> bool {
        self.since.is_none_or(|since| received >= since)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct StandardWindow {
    bus: FeedbackWindow,
    losses: u64,
}

#[derive(Default)]
struct StandardReception {
    cutoff: u64,
    losses: u64,
}

enum Reservation {
    Fencing,
    Active {
        since: Instant,
        frames: VecDeque<Frame>,
    },
    Failed(String),
}

enum Traffic {
    Ordinary(FeedbackWindow),
    Maintenance(Reservation),
}

struct State {
    generation: BusGeneration,
    connected: bool,
    // Some transports queue frames before exposing them without a host timestamp.
    received_count: Option<Box<dyn Fn() -> u64 + Send + Sync>>,
    receive_cutoff: u64,
    standard: HashMap<u16, StandardReception>,
    traffic: Traffic,
}

pub(super) struct BusAccess {
    state: Mutex<State>,
    received: Condvar,
}

impl Default for BusAccess {
    fn default() -> Self {
        Self {
            state: Mutex::new(State {
                generation: BusGeneration::INITIAL,
                connected: false,
                received_count: None,
                receive_cutoff: 0,
                standard: HashMap::new(),
                traffic: Traffic::Ordinary(FeedbackWindow::INITIAL),
            }),
            received: Condvar::new(),
        }
    }
}

impl BusAccess {
    pub(super) fn ordinary_generation(&self) -> Option<BusGeneration> {
        self.ordinary_traffic().map(|(generation, _)| generation)
    }

    pub(super) fn feedback_window(&self) -> Option<FeedbackWindow> {
        self.ordinary_traffic().map(|(_, window)| window)
    }

    pub(super) fn ordinary_traffic(&self) -> Option<(BusGeneration, FeedbackWindow)> {
        let state = self.state.lock();
        match state.traffic {
            Traffic::Ordinary(window) => Some((state.generation, window)),
            Traffic::Maintenance(_) => None,
        }
    }

    pub(super) fn standard_window(&self, id: u16) -> Option<StandardWindow> {
        self.state.lock().standard_window(id)
    }

    pub(super) fn begin_standard_write(&self, window: StandardWindow, id: u16) -> bool {
        let mut state = self.state.lock();
        if state.standard_window(id) != Some(window) {
            return false;
        }
        // GS-USB counts arrivals before waking its receiver. Exclude replies already queued at TX.
        let cutoff = state.received_count.as_ref().map_or(0, |count| count());
        state.standard.entry(id).or_default().cutoff = cutoff;
        true
    }

    pub(super) fn reject_during_maintenance(&self, received: Instant, sequence: Option<u64>) {
        let mut state = self.state.lock();
        if sequence.is_none_or(|n| n > state.receive_cutoff)
            && matches!(state.traffic, Traffic::Maintenance(Reservation::Active { since, .. }) if received >= since)
        {
            state.traffic = Traffic::Maintenance(Reservation::Failed(
                "unexpected frame outside the extended eight-byte firmware protocol during maintenance".into()
            ));
            self.received.notify_all();
        }
    }

    pub(super) fn route_standard(
        &self,
        bus: &BusName,
        frame: StandardFrame,
        received: Instant,
        sequence: Option<u64>,
        ordinary: &Sender<ReceivedStandardFrame>,
    ) {
        let mut state = self.state.lock();
        let id = frame.id();
        let Some(window) = state.standard_window(id) else {
            drop(state);
            self.reject_during_maintenance(received, sequence);
            return;
        };
        let receive_cutoff = state.receive_cutoff;
        // Only locally polled IDs can publish hand feedback or accumulate loss state.
        let Some(reception) = state.standard.get_mut(&id) else {
            return;
        };
        if window.bus.accepts(received)
            && sequence.is_none_or(|n| n > receive_cutoff && n > reception.cutoff)
            && ordinary
                .try_send(ReceivedStandardFrame {
                    bus: bus.clone(),
                    frame,
                    received,
                    window,
                })
                .is_err()
        {
            // Invalidate this ID's queued replies, readings and queued targets together.
            reception.losses = reception.losses.wrapping_add(1);
        }
    }

    pub(super) fn connected(&self, received_count: Option<Box<dyn Fn() -> u64 + Send + Sync>>) {
        let mut state = self.state.lock();
        state.connected = true;
        state.received_count = received_count;
        state.receive_cutoff = 0;
        state.standard.clear();
    }

    pub(super) fn disconnected(&self, detail: &str) {
        let mut state = self.state.lock();
        if state.connected && matches!(state.traffic, Traffic::Ordinary(_)) {
            state.generation.0 += 1;
            state.traffic = Traffic::Ordinary(FeedbackWindow {
                since: Some(Instant::now()),
                generation: state.generation,
            });
        }
        state.connected = false;
        state.received_count = None;
        if let Traffic::Maintenance(reservation) = &mut state.traffic
            && !matches!(reservation, Reservation::Failed(_))
        {
            *reservation = Reservation::Failed(detail.into());
            self.received.notify_all();
        }
    }

    pub(super) fn reserve(
        self: &Arc<Self>,
        bus: BusName,
        requests: Sender<MaintenanceRequest>,
    ) -> Result<MaintenanceBus> {
        let session = {
            let mut state = self.state.lock();
            if !state.connected {
                bail!("CAN bus {bus} has no active transport");
            }
            if matches!(state.traffic, Traffic::Maintenance(_)) {
                bail!("CAN bus {bus} already has a maintenance reservation");
            }
            state.generation.0 += 1;
            state.traffic = Traffic::Maintenance(Reservation::Fencing);
            MaintenanceBus {
                bus,
                access: self.clone(),
                requests,
                generation: state.generation,
                sending: Mutex::new(()),
            }
        };
        session.request(MaintenanceWork::Fence)?;
        Ok(session)
    }

    pub(super) fn activate(&self, generation: BusGeneration) {
        let mut state = self.state.lock();
        if state.generation == generation
            && matches!(state.traffic, Traffic::Maintenance(Reservation::Fencing))
        {
            state.cut_off_pending_receives();
            state.traffic = Traffic::Maintenance(Reservation::Active {
                since: Instant::now(),
                frames: VecDeque::new(),
            });
        }
    }

    pub(super) fn route(
        &self,
        received: ReceivedFrame,
        ordinary: &Sender<ReceivedFrame>,
        sequence: Option<u64>,
    ) -> Result<(), String> {
        let mut state = self.state.lock();
        if sequence.is_some_and(|sequence| sequence <= state.receive_cutoff) {
            return Ok(());
        }
        match &mut state.traffic {
            Traffic::Ordinary(window) => {
                if window.accepts(received.received) {
                    ordinary
                        .try_send(received)
                        .map_err(|_| "CAN receive queue is full or disconnected")?;
                }
            }
            Traffic::Maintenance(reservation) => {
                if let Reservation::Active { since, frames } = reservation
                    && received.received >= *since
                {
                    if frames.len() >= RECEIVE_CAPACITY {
                        let detail = "maintenance CAN receive queue overflow";
                        *reservation = Reservation::Failed(detail.into());
                        self.received.notify_all();
                        return Err(detail.into());
                    }
                    frames.push_back(received.frame.into());
                    self.received.notify_one();
                }
            }
        }
        Ok(())
    }
}

impl State {
    fn standard_window(&self, id: u16) -> Option<StandardWindow> {
        match self.traffic {
            Traffic::Ordinary(bus) if self.connected => Some(StandardWindow {
                bus,
                losses: self.standard.get(&id).map_or(0, |rx| rx.losses),
            }),
            _ => None,
        }
    }

    fn cut_off_pending_receives(&mut self) {
        if let Some(received_count) = &self.received_count {
            self.receive_cutoff = received_count();
        }
    }

    fn reservation(&mut self, generation: BusGeneration) -> Result<&mut Reservation, String> {
        if self.generation == generation
            && let Traffic::Maintenance(reservation) = &mut self.traffic
        {
            return match reservation {
                Reservation::Failed(detail) => Err(detail.clone()),
                other => Ok(other),
            };
        }
        Err("maintenance reservation ended".into())
    }
}

pub(super) struct MaintenanceRequest {
    pub(super) generation: BusGeneration,
    pub(super) work: MaintenanceWork,
    pub(super) completion: Sender<Result<(), String>>,
}

#[derive(Clone, Copy)]
pub(super) enum MaintenanceWork {
    Fence,
    Write(CanFrame),
}

impl BusAccess {
    pub(super) fn check_request(&self, request: &MaintenanceRequest) -> Result<(), String> {
        self.state
            .lock()
            .reservation(request.generation)
            .and_then(|reservation| match (request.work, reservation) {
                (MaintenanceWork::Fence, Reservation::Fencing)
                | (MaintenanceWork::Write(_), Reservation::Active { .. }) => Ok(()),
                _ => Err("maintenance reservation is in the wrong phase".into()),
            })
    }
}

/// Exclusive access to one physical CAN bus. Dropping it restores ordinary traffic.
#[must_use = "keep the maintenance reservation alive while using the CAN bus"]
pub(crate) struct MaintenanceBus {
    bus: BusName,
    access: Arc<BusAccess>,
    requests: Sender<MaintenanceRequest>,
    generation: BusGeneration,
    sending: Mutex<()>,
}

impl MaintenanceBus {
    pub(crate) fn send(&self, frame: Frame) -> Result<()> {
        if frame.id > 0x1fff_ffff {
            bail!("CAN bus {}: invalid extended CAN ID", self.bus);
        }
        let _sending = self.sending.lock();
        self.request(MaintenanceWork::Write(frame.into()))
    }

    pub(crate) fn recv(&self, timeout: Duration) -> Result<Option<Frame>> {
        let started = Instant::now();
        let mut state = self.access.state.lock();
        loop {
            if let Reservation::Active { frames, .. } = state
                .reservation(self.generation)
                .map_err(|detail| self.error(detail))?
                && let Some(frame) = frames.pop_front()
            {
                return Ok(Some(frame));
            }
            let remaining = timeout.saturating_sub(started.elapsed());
            if remaining.is_zero() {
                return Ok(None);
            }
            self.access.received.wait_for(&mut state, remaining);
        }
    }

    fn request(&self, work: MaintenanceWork) -> Result<()> {
        let (completion, result) = bounded(1);
        {
            let mut state = self.access.state.lock();
            state
                .reservation(self.generation)
                .map_err(|detail| self.error(detail))?;
            self.requests
                .try_send(MaintenanceRequest {
                    generation: self.generation,
                    work,
                    completion,
                })
                .map_err(|_| self.error("maintenance transmit worker unavailable"))?;
        }

        result
            .recv()
            .map_err(|_| self.error("maintenance transmit worker disconnected"))?
            .map_err(|detail| self.error(detail))?;
        self.access
            .state
            .lock()
            .reservation(self.generation)
            .map_err(|detail| self.error(detail))?;
        Ok(())
    }

    fn error(&self, detail: impl std::fmt::Display) -> anyhow::Error {
        anyhow!("CAN bus {}: {detail}", self.bus)
    }
}

impl Drop for MaintenanceBus {
    fn drop(&mut self) {
        let mut state = self.access.state.lock();
        state.cut_off_pending_receives();
        state.traffic = Traffic::Ordinary(FeedbackWindow {
            since: Some(Instant::now()),
            generation: self.generation,
        });
    }
}

#[cfg(test)]
mod tests {
    use std::thread;

    use super::*;

    fn reserve_on_connected_bus(access: &Arc<BusAccess>) -> MaintenanceBus {
        let (requests, pending) = bounded::<MaintenanceRequest>(1);
        thread::scope(|scope| {
            scope.spawn(|| {
                let request = pending.recv().unwrap();
                assert!(matches!(request.work, MaintenanceWork::Fence));
                access.activate(request.generation);
                request.completion.send(Ok(())).unwrap();
            });
            access.reserve(BusName::from("test"), requests).unwrap()
        })
    }

    #[test]
    fn usb_hand_poll_discards_preexisting_replies_for_only_its_id() {
        let access = BusAccess::default();
        let count = Arc::new(std::sync::atomic::AtomicU64::new(0));
        access.connected(Some(Box::new({
            let count = count.clone();
            move || count.load(std::sync::atomic::Ordering::Relaxed)
        })));
        let window = access.standard_window(0x27).unwrap();
        assert!(access.begin_standard_write(window, 0x28));
        count.store(12, std::sync::atomic::Ordering::Relaxed);
        assert!(access.begin_standard_write(window, 0x27));
        let (tx, rx) = bounded(2);
        for (id, sequence) in [(0x27, 12), (0x27, 13), (0x28, 12)] {
            let frame = StandardFrame::new(id, &[0x01; 7]).unwrap();
            access.route_standard(
                &BusName::from("can"),
                frame,
                Instant::now(),
                Some(sequence),
                &tx,
            );
        }
        assert_eq!(
            rx.try_iter().map(|p| p.frame.id()).collect::<Vec<_>>(),
            [0x27, 0x28]
        );
    }

    #[test]
    fn dropped_hand_fault_invalidates_only_its_readings_and_queued_writes() {
        let access = BusAccess::default();
        access.connected(None);
        let bus = BusName::from("can");
        let (tx, rx) = bounded(1);
        let route = |id, data: &[u8]| {
            let frame = StandardFrame::new(id, data).unwrap();
            access.route_standard(&bus, frame, Instant::now(), None, &tx);
        };
        let right = access.standard_window(0x27).unwrap();
        let left = access.standard_window(0x28).unwrap();
        let motors = access.feedback_window().unwrap();
        assert!(access.begin_standard_write(right, 0x27));
        assert!(access.begin_standard_write(left, 0x28));
        route(0x99, &[0x01; 7]);
        assert!(rx.is_empty());
        route(0x27, &[0x01; 7]);
        route(0x27, &[0x35, 0, 0, 1, 0, 0, 0]);
        let after_loss = access.standard_window(0x27).unwrap();
        assert_ne!(rx.recv().unwrap().window, after_loss);
        assert!(!access.begin_standard_write(right, 0x27));
        assert!(access.begin_standard_write(left, 0x28));
        route(0x28, &[0x35, 0, 0, 0, 0, 0, 0]);
        assert_eq!(rx.recv().unwrap().window, left);
        assert_eq!(access.feedback_window(), Some(motors));
        assert!(access.begin_standard_write(after_loss, 0x27));
        route(0x27, &[0x35, 0, 0, 0, 0, 0, 0]);
        assert_eq!(rx.recv().unwrap().window, after_loss);
    }

    #[test]
    fn receive_overflow_invalidates_buffered_frames_and_writes() {
        let access = Arc::new(BusAccess::default());
        access.connected(None);
        let bus = reserve_on_connected_bus(&access);
        let (ordinary, monitor) = bounded(1);
        let frame = ReceivedFrame {
            bus: BusName::from("test"),
            frame: CanFrame {
                id: 1,
                data: [1; 8],
            },
            received: Instant::now(),
        };
        for _ in 0..RECEIVE_CAPACITY {
            access.route(frame.clone(), &ordinary, None).unwrap();
        }
        assert!(access.route(frame.clone(), &ordinary, None).is_err());
        assert!(
            bus.recv(Duration::ZERO)
                .unwrap_err()
                .to_string()
                .contains("overflow")
        );
        assert!(
            bus.send(frame.frame.into())
                .unwrap_err()
                .to_string()
                .contains("overflow")
        );
        assert!(monitor.is_empty());

        drop(bus);
        access
            .route(
                ReceivedFrame {
                    received: Instant::now(),
                    ..frame
                },
                &ordinary,
                None,
            )
            .unwrap();
        assert_eq!(monitor.try_recv().unwrap().frame.id, 1);
    }

    #[test]
    fn disconnect_wakes_receivers_and_reconnect_cannot_reuse_the_reservation() {
        let access = Arc::new(BusAccess::default());
        access.connected(None);
        let bus = reserve_on_connected_bus(&access);

        thread::scope(|scope| {
            let (started, waiting) = bounded(1);
            let active = &bus;
            let result = scope.spawn(move || {
                started.send(()).unwrap();
                active.recv(Duration::from_secs(3))
            });
            waiting.recv().unwrap();
            access.disconnected("transport disconnected");
            access.connected(None);
            assert!(
                result
                    .join()
                    .unwrap()
                    .unwrap_err()
                    .to_string()
                    .contains("transport disconnected")
            );
            assert!(bus.recv(Duration::ZERO).is_err());
            assert!(access.reserve(BusName::from("test"), bounded(1).0).is_err());
        });

        drop(bus);
        let new_bus = reserve_on_connected_bus(&access);
        assert_eq!(new_bus.recv(Duration::ZERO).unwrap(), None);
    }
}

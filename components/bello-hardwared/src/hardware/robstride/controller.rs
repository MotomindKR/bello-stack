use std::collections::{BTreeMap, HashSet, VecDeque};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64};
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use parking_lot::{Mutex, RwLock, RwLockWriteGuard};
use robstride_protocol::{
    ControlCommand, active_report_frame, control_frame, enable_frame, param_write_u8_frame,
    stop_frame,
};

use super::health::{MotorFaultCause, RUNNING_MODE_STATUS, ThermalHealth, classify_feedback};
use super::velocity::MotorVelocityFilter;
use super::{Feedback, FirmwareVersion, MotorSpec};
use crate::config::MotorVelocityFilterConfig;
use crate::domain::{
    BusName, DeviceStatus, GroupName, ImpedanceCommand, MotorName, MotorTelemetry, TelemetryPayload,
};
use crate::hardware::can::{
    BusError, BusHandle, CanFrame, FeedbackWindow, PendingBatch, PeriodicControl,
};
use crate::hardware::lifecycle::DeviceLifecycle;
use crate::telemetry::Telemetry;

const RUN_MODE_INDEX: u16 = 0x7005;
const IMPEDANCE_RUN_MODE: u8 = 0;

#[derive(Default)]
struct PendingControlBatch {
    started: Option<Instant>,
    motors: HashSet<MotorName>,
    buses: BTreeMap<BusName, (BusHandle, Vec<CanFrame>)>,
}

pub(super) struct ControlBatcher {
    group: GroupName,
    expected_motors: usize,
    fresh_for: Duration,
    pending: Mutex<PendingControlBatch>,
}

impl ControlBatcher {
    pub(super) fn new(group: GroupName, expected_motors: usize, fresh_for: Duration) -> Self {
        Self {
            group,
            expected_motors,
            fresh_for,
            pending: Mutex::new(PendingControlBatch::default()),
        }
    }

    fn submit(&self, motor: &MotorName, bus: &BusHandle, frame: CanFrame) -> Result<(), BusError> {
        let mut pending = self.pending.lock();
        if !pending.motors.insert(motor.clone()) {
            *pending = PendingControlBatch::default();
            return Err(BusError::ControlBatchInterrupted {
                group: self.group.clone(),
            });
        }
        let started = *pending.started.get_or_insert_with(Instant::now);
        pending
            .buses
            .entry(bus.spec.name.clone())
            .or_insert_with(|| (bus.clone(), Vec::new()))
            .1
            .push(frame);
        if pending.motors.len() != self.expected_motors {
            return Ok(());
        }

        let batches = std::mem::take(&mut pending.buses);
        *pending = PendingControlBatch::default();
        drop(pending);
        let expires_at = started + self.fresh_for;
        // A failed bus must not prevent the other buses from receiving this tick.
        let mut first_error = None;
        for (bus, frames) in batches.into_values() {
            if let Err(error) = bus.enqueue_control_batch(frames, started, expires_at) {
                if first_error.is_none() {
                    first_error = Some(error);
                } else {
                    tracing::error!(group=%self.group, %error, "additional CAN bus rejected control batch");
                }
            }
        }
        first_error.map_or(Ok(()), Err)
    }
}

#[derive(Clone, Debug)]
pub(crate) struct MotorFault {
    pub(crate) cause: MotorFaultCause,
    pub(crate) detail: String,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct TimedFeedback {
    pub(crate) value: Feedback,
    pub(crate) published_velocity: f64,
    pub(crate) received: Instant,
}

#[derive(Clone, Default)]
pub(crate) struct FeedbackHistory {
    pub(crate) latest: Option<TimedFeedback>,
    pub(crate) previous: VecDeque<TimedFeedback>,
}

impl FeedbackHistory {
    pub(crate) fn filter(mut self, matches: impl Fn(&TimedFeedback) -> bool) -> Self {
        self.latest = self.latest.filter(&matches);
        self.previous.retain(matches);
        self
    }

    fn clear(&mut self) {
        self.latest = None;
        self.previous.clear();
    }

    fn record(&mut self, sample: TimedFeedback, history_window: Duration) {
        if !history_window.is_zero()
            && let Some(latest) = self.latest
        {
            // An extended 8-byte classic CAN frame takes at least 128 µs at 1 Mbit/s.
            let capacity = history_window.as_micros().div_ceil(128) as usize;
            while self.previous.back().is_some_and(|oldest| {
                sample.received.saturating_duration_since(oldest.received) > history_window
                    || self.previous.len() >= capacity
            }) {
                self.previous.pop_back();
            }
            if sample.received.saturating_duration_since(latest.received) <= history_window {
                self.previous.push_front(latest);
            }
        }
        self.latest = Some(sample);
    }
}

struct OperatingFeedback {
    since: Instant,
    confirmed: bool,
}

#[derive(Default)]
struct FirmwareDiscovery {
    bus_transition: u64,
    requested: Option<Instant>,
    version: Option<FirmwareVersion>,
}

struct FeedbackState {
    window: FeedbackWindow,
    filter: MotorVelocityFilter,
    samples: FeedbackHistory,
    firmware: FirmwareDiscovery,
    operating: Option<OperatingFeedback>,
    current_fault: Option<MotorFault>,
    latched_fault: Option<MotorFault>,
}

impl FeedbackState {
    fn refresh(&mut self, window: FeedbackWindow) {
        if self.window != window {
            self.window = window;
            self.samples.clear();
            self.firmware = FirmwareDiscovery::default();
            self.operating = None;
            self.filter.reset();
        }
    }
}

pub(crate) struct MotorRecovery<'a> {
    state: RwLockWriteGuard<'a, FeedbackState>,
    pub(crate) feedback: FeedbackHistory,
}

impl MotorRecovery<'_> {
    pub(crate) fn clear_latched_fault(&mut self) {
        self.state.latched_fault = None;
    }
}

pub(super) struct FeedbackProcessingConfig {
    pub(super) timeout: Duration,
    pub(super) velocity_filter: MotorVelocityFilterConfig,
    pub(super) history_window: Duration,
}

struct MonitoringRequest {
    window: FeedbackWindow,
    bus_transition: u64,
    requested: Instant,
}

#[derive(Clone)]
pub(crate) struct MotorController {
    pub(crate) spec: MotorSpec,
    pub(crate) group: GroupName,
    bus: BusHandle,
    control_batcher: Arc<ControlBatcher>,
    feedback: Arc<RwLock<FeedbackState>>,
    monitoring_request: Arc<Mutex<Option<MonitoringRequest>>>,
    periodic_reporting: Arc<Mutex<bool>>,
    thermal_health: Arc<Mutex<ThermalHealth>>,
    feedback_timeout: Duration,
    feedback_history_window: Duration,
    lifecycle: DeviceLifecycle,
    telemetry: Telemetry,
}

impl MotorController {
    pub(crate) fn periodic_control(
        &self,
        period: Duration,
        lease: Arc<AtomicU64>,
        shutdown: Arc<AtomicBool>,
    ) -> PeriodicControl {
        self.bus
            .periodic_control(&self.group, period, lease, shutdown)
    }

    pub(super) fn new(
        spec: MotorSpec,
        group: GroupName,
        bus: BusHandle,
        control_batcher: Arc<ControlBatcher>,
        feedback_processing: FeedbackProcessingConfig,
        lifecycle: DeviceLifecycle,
        telemetry: Telemetry,
    ) -> Self {
        Self {
            spec,
            group,
            bus,
            control_batcher,
            feedback: Arc::new(RwLock::new(FeedbackState {
                window: FeedbackWindow::INITIAL,
                filter: MotorVelocityFilter::new(
                    feedback_processing.velocity_filter.cutoff_hz,
                    feedback_processing.timeout,
                ),
                samples: FeedbackHistory::default(),
                firmware: FirmwareDiscovery::default(),
                operating: None,
                current_fault: None,
                latched_fault: None,
            })),
            monitoring_request: Arc::new(Mutex::new(None)),
            periodic_reporting: Arc::new(Mutex::new(true)),
            thermal_health: Arc::new(Mutex::new(ThermalHealth::default())),
            feedback_timeout: feedback_processing.timeout,
            feedback_history_window: feedback_processing.history_window,
            lifecycle,
            telemetry,
        }
    }

    pub(super) fn lifecycle(&self) -> &DeviceLifecycle {
        &self.lifecycle
    }
    pub(crate) fn status(&self) -> DeviceStatus {
        self.lifecycle.status()
    }

    pub(crate) fn firmware_version(&self) -> Option<String> {
        let state = self.feedback.read();
        self.current_version(&state, self.bus.feedback_window()?)
            .map(|v| v.to_string())
    }

    fn current_version(
        &self,
        state: &FeedbackState,
        window: FeedbackWindow,
    ) -> Option<FirmwareVersion> {
        let bus = self.bus.status();
        (state.window == window
            && bus.state.is_online()
            && bus.transition_count == state.firmware.bus_transition
            && state
                .samples
                .latest
                .is_some_and(|sample| sample.received.elapsed() <= self.feedback_timeout))
        .then_some(state.firmware.version)
        .flatten()
    }

    pub(crate) fn verified_model_window(&self) -> Result<FeedbackWindow> {
        let window = self
            .bus
            .feedback_window()
            .ok_or_else(|| self.bus.maintenance_error())?;
        let detail = || {
            format!(
                "motor {}: waiting for firmware identification of {}",
                self.spec.name, self.spec.model
            )
        };
        let version = self
            .current_version(&self.feedback.read(), window)
            .with_context(detail)?;
        version
            .check_model(&self.spec.model)
            .with_context(|| format!("motor {}", self.spec.name))?;
        Ok(window)
    }

    pub(super) fn record_version(&self, version: [u8; 4], received: Instant) {
        let mut state = self.feedback.write();
        if self.bus.feedback_window() == Some(state.window)
            && state.window.accepts(received)
            && self.bus.status().transition_count == state.firmware.bus_transition
            && state.firmware.requested.is_some_and(|request| {
                received
                    .checked_duration_since(request)
                    .is_some_and(|age| age <= Duration::from_millis(200))
            })
        {
            state.firmware.version = Some(FirmwareVersion(version));
            state.firmware.requested = None;
            if let Some(sample) = state.samples.latest {
                self.update_health(&mut state, sample.value, sample.received);
            }
        }
    }

    fn probe_firmware_version(&self, window: FeedbackWindow, bus_transition: u64) {
        let mut state = self.feedback.write();
        if state.firmware.bus_transition != bus_transition {
            state.firmware = FirmwareDiscovery {
                bus_transition,
                ..Default::default()
            };
        }
        if state.window != window
            || state.firmware.version.is_some()
            || !state
                .samples
                .latest
                .is_some_and(|sample| sample.received.elapsed() <= self.feedback_timeout)
            || state
                .firmware
                .requested
                .is_some_and(|request| request.elapsed() < Duration::from_millis(500))
        {
            return;
        }
        let request = robstride_protocol::firmware_version_request(
            self.bus.spec.host_id,
            self.spec.address.id,
        );
        let requested = Instant::now();
        if self
            .bus
            .submit_configuration_batch(window, vec![request.into()])
            .is_ok()
        {
            state.firmware.requested = Some(requested);
        }
    }

    pub(crate) fn feedback(&self) -> Option<TimedFeedback> {
        let state = self.feedback.read();
        state.samples.latest.filter(|feedback| {
            self.bus
                .feedback_window()
                .is_some_and(|window| window == state.window && window.accepts(feedback.received))
        })
    }

    pub(crate) fn feedback_history(&self) -> FeedbackHistory {
        let state = self.feedback.read();
        let window = self.bus.feedback_window();
        state.samples.clone().filter(|sample| {
            window.is_some_and(|window| window == state.window && window.accepts(sample.received))
                && state.operating.as_ref().is_none_or(|operating| {
                    sample.received >= operating.since
                        && sample.value.mode_status == RUNNING_MODE_STATUS
                })
        })
    }

    pub(crate) fn control_fault(&self) -> Option<MotorFault> {
        let state = self.feedback.read();
        if self.bus.feedback_window() != Some(state.window)
            || (state.window != FeedbackWindow::INITIAL && state.samples.latest.is_none())
        {
            return Some(MotorFault {
                cause: MotorFaultCause::Communication,
                detail: format!(
                    "waiting for fresh feedback on CAN bus {}",
                    self.bus.spec.name
                ),
            });
        }
        if let Some(fault) = state
            .latched_fault
            .as_ref()
            .or(state.current_fault.as_ref())
        {
            return Some(fault.clone());
        }
        let status = self.lifecycle.status();
        (!status.state.is_online()).then(|| MotorFault {
            cause: MotorFaultCause::Communication,
            detail: format!("{} ({})", status.state, status.detail),
        })
    }

    pub(crate) fn feedback_ready(&self) -> bool {
        let state = self.feedback.read();
        let Some(operating) = &state.operating else {
            return false;
        };
        operating.confirmed
            && self.bus.feedback_window() == Some(state.window)
            && state.latched_fault.is_none()
            && self.lifecycle.state().is_online()
            && state.samples.latest.is_some_and(|feedback| {
                feedback.received >= operating.since
                    && feedback.received.elapsed() <= self.feedback_timeout
            })
    }

    pub(crate) fn recovery_feedback(&self) -> Option<MotorRecovery<'_>> {
        let state = self.feedback.write();
        let latest = state.samples.latest?;
        if self.bus.feedback_window() != Some(state.window)
            || !self.bus.status().state.is_online()
            || !self.lifecycle.state().is_online()
            || state.current_fault.is_some()
            || latest.received.elapsed() > self.feedback_timeout
        {
            return None;
        }
        Some(MotorRecovery {
            feedback: state
                .samples
                .clone()
                .filter(|sample| sample.value.fault_bits == 0),
            state,
        })
    }

    pub(crate) fn configure_enable(&self) -> Result<()> {
        let window = self.verified_model_window()?;
        *self.periodic_reporting.lock() = true;
        *self.monitoring_request.lock() = None;
        {
            let mut state = self.feedback.write();
            state.samples.clear();
            state.operating = None;
            state.filter.reset();
        }
        self.bus.enqueue_configuration_batch(
            window,
            vec![
                param_write_u8_frame(
                    self.bus.spec.host_id,
                    self.spec.address.id,
                    RUN_MODE_INDEX,
                    IMPEDANCE_RUN_MODE,
                )
                .into(),
                active_report_frame(self.bus.spec.host_id, self.spec.address.id, true).into(),
                enable_frame(self.bus.spec.host_id, self.spec.address.id).into(),
            ],
        )?;
        let mut state = self.feedback.write();
        if self.bus.feedback_window() != Some(window) {
            return Err(self.bus.maintenance_error().into());
        }
        state.refresh(window);
        self.lifecycle
            .await_feedback("motor enabled; waiting for fresh operating feedback");
        state.operating = Some(OperatingFeedback {
            since: Instant::now(),
            confirmed: false,
        });
        Ok(())
    }

    pub(crate) fn set_periodic_reporting(&self, enabled: bool) -> Result<(), BusError> {
        let mut desired = self.periodic_reporting.lock();
        let window = self
            .bus
            .feedback_window()
            .ok_or_else(|| self.bus.maintenance_error())?;
        if *desired == enabled {
            return Ok(());
        }
        let result = self.bus.enqueue_configuration_batch(
            window,
            vec![active_report_frame(self.bus.spec.host_id, self.spec.address.id, enabled).into()],
        );
        if self.bus.feedback_window() == Some(window) {
            *desired = enabled;
            *self.monitoring_request.lock() = result.is_ok().then(|| MonitoringRequest {
                window,
                bus_transition: self.bus.status().transition_count,
                requested: Instant::now(),
            });
        }
        result
    }

    pub(crate) fn send_control(&self, command: ImpedanceCommand) -> Result<(), BusError> {
        self.control_batcher.submit(
            &self.spec.name,
            &self.bus,
            control_frame(
                self.spec.params,
                protocol_command(self.spec.address.id, command),
            )
            .into(),
        )
    }

    pub(crate) fn control_frame(&self, command: ImpedanceCommand) -> CanFrame {
        control_frame(
            self.spec.params,
            protocol_command(self.spec.address.id, command),
        )
        .into()
    }

    pub(crate) fn safety_stop_frame(&self, clear_fault: bool) -> CanFrame {
        stop_frame(self.bus.spec.host_id, self.spec.address.id, clear_fault).into()
    }

    pub(crate) fn submit_safety_batch(
        &self,
        frames: Vec<CanFrame>,
    ) -> Result<PendingBatch, BusError> {
        self.bus.submit_safety_batch(frames)
    }

    pub(crate) fn stop_expecting_operating_feedback(&self) {
        self.feedback.write().operating = None;
    }

    pub(super) fn accepts_feedback_target(&self, target: u8) -> bool {
        target == self.bus.spec.host_id
    }

    fn mark_fault(&self, state: &mut FeedbackState, fault: MotorFault) {
        self.lifecycle.enter_fault(fault.detail.clone());
        state.current_fault = Some(fault);
    }

    pub(super) fn sync_bus(&self) {
        let Some(window) = self.bus.feedback_window() else {
            return;
        };
        self.feedback.write().refresh(window);
        let bus = self.bus.status();
        if bus.state.is_online() {
            // Serialize with reporting changes; monitoring must not re-enable
            // periodic reports while a group relies on command replies.
            let periodic_reporting = self.periodic_reporting.lock();
            if !*periodic_reporting {
                return;
            }
            self.probe_firmware_version(window, bus.transition_count);
            let feedback_is_fresh = self
                .feedback()
                .is_some_and(|feedback| feedback.received.elapsed() <= self.feedback_timeout);
            let mut monitoring_request = self.monitoring_request.lock();
            let current_request = monitoring_request.as_ref().filter(|request| {
                request.window == window && request.bus_transition == bus.transition_count
            });
            if current_request.is_some_and(|request| {
                feedback_is_fresh || request.requested.elapsed() < self.feedback_timeout
            }) {
                return;
            }
            let operating_feedback_expected = self.feedback.read().operating.is_some();
            if !operating_feedback_expected {
                self.lifecycle.await_feedback(format!(
                    "requesting active feedback on CAN bus {}",
                    self.bus.spec.name
                ));
            }
            match self.bus.enqueue_configuration_batch(
                window,
                vec![active_report_frame(self.bus.spec.host_id, self.spec.address.id, true).into()],
            ) {
                Ok(()) => {
                    *monitoring_request = Some(MonitoringRequest {
                        window,
                        bus_transition: bus.transition_count,
                        requested: Instant::now(),
                    })
                }
                Err(BusError::Maintenance { .. }) => {}
                Err(error) => self.lifecycle.degrade_or_update(format!(
                    "could not request active feedback on CAN bus {}: {error}",
                    self.bus.spec.name
                )),
            }
            return;
        }
        *self.monitoring_request.lock() = None;
        let detail = format!(
            "CAN bus {} unavailable: {} ({})",
            self.bus.spec.name, bus.state, bus.detail
        );
        let mut state = self.feedback.write();
        state.firmware = FirmwareDiscovery::default();
        state.current_fault = Some(MotorFault {
            cause: MotorFaultCause::Communication,
            detail: detail.clone(),
        });
        self.lifecycle.begin_reconnect(detail);
    }

    pub(super) fn check_feedback_watchdog(&self) {
        self.check_feedback_age(&mut self.feedback.write());
    }

    fn check_feedback_age(&self, state: &mut FeedbackState) {
        if self.bus.feedback_window() != Some(state.window) || !self.bus.status().state.is_online()
        {
            return;
        }
        let Some(operating) = &state.operating else {
            return;
        };
        let stale_for = match state.samples.latest {
            Some(feedback) if feedback.received >= operating.since => feedback.received.elapsed(),
            _ => operating.since.elapsed(),
        };
        if stale_for >= self.feedback_timeout {
            self.mark_fault(
                state,
                MotorFault {
                    cause: MotorFaultCause::StaleFeedback,
                    detail: format!(
                        "no fresh motor feedback within {} ms",
                        self.feedback_timeout.as_millis()
                    ),
                },
            );
        }
    }

    pub(super) fn record_received_feedback(&self, value: Feedback, received: Instant) {
        let published_velocity = {
            let mut state = self.feedback.write();
            let Some(window) = self
                .bus
                .feedback_window()
                .filter(|window| window.accepts(received))
            else {
                return;
            };
            state.refresh(window);
            if state.samples.latest.is_some_and(|previous| {
                received.saturating_duration_since(previous.received) > self.feedback_timeout
            }) {
                state.firmware = FirmwareDiscovery::default();
            }
            let published_velocity = state.filter.apply(value.velocity, received);
            state.samples.record(
                TimedFeedback {
                    value,
                    published_velocity,
                    received,
                },
                self.feedback_history_window,
            );
            self.update_health(&mut state, value, received);
            published_velocity
        };
        self.telemetry.send(TelemetryPayload::Motor(MotorTelemetry {
            group: self.group.clone(),
            motor: self.spec.name.clone(),
            position: value.position,
            velocity: published_velocity,
            torque: value.torque,
            temperature: value.temperature,
            fault_bits: value.fault_bits,
            mode_status: value.mode_status,
            feedback_age_ms: received.elapsed().as_millis().min(u64::MAX as u128) as u64,
        }));
    }

    fn update_health(&self, state: &mut FeedbackState, value: Feedback, received: Instant) {
        let Some(version) = state.firmware.version else {
            if received.elapsed() >= self.feedback_timeout {
                self.check_feedback_age(state);
                return;
            }
            self.lifecycle.degrade_or_update(format!(
                "waiting for firmware identification of {}",
                self.spec.model
            ));
            return;
        };
        if let Err(error) = version.check_model(&self.spec.model) {
            self.lifecycle.enter_fault(error.to_string());
            return;
        }
        let thermal_fault = self.thermal_health.lock().fault_detail(
            value.temperature,
            self.spec.health.maximum_temperature_c,
            self.spec.health.temperature_recovery_c,
            Duration::from_millis(self.spec.health.temperature_recovery_duration_ms),
            received,
        );
        let operating = state
            .operating
            .as_mut()
            .filter(|operating| received >= operating.since);
        let fault = classify_feedback(value, &self.spec, operating.is_some(), thermal_fault);

        if let Some((cause, detail)) = fault {
            let fault = MotorFault { cause, detail };
            // A non-running mode can precede the first operating sample after enable.
            if operating.is_some_and(|operating| {
                cause != MotorFaultCause::ModeStatus || operating.confirmed
            }) {
                state.latched_fault.get_or_insert_with(|| fault.clone());
            }
            self.mark_fault(state, fault);
        } else if received.elapsed() >= self.feedback_timeout {
            self.check_feedback_age(state);
        } else {
            if let Some(operating) = operating {
                operating.confirmed = true;
            }
            state.current_fault = None;
            if value.temperature >= self.spec.health.temperature_warning_c {
                self.lifecycle.mark_online(format!(
                    "temperature warning: {:.1} C is at or above {:.1} C",
                    value.temperature, self.spec.health.temperature_warning_c
                ));
            } else {
                self.lifecycle.mark_online("healthy motor feedback");
            }
        }
    }
}

fn protocol_command(motor_id: u8, command: ImpedanceCommand) -> ControlCommand {
    ControlCommand {
        motor_id,
        position: command.position,
        velocity: command.velocity,
        torque: command.torque,
        kp: command.kp,
        kd: command.kd,
    }
}

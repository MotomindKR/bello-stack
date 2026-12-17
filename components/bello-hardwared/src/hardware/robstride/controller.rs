use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64};
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use parking_lot::{Mutex, RwLock, RwLockWriteGuard};
use robstride_protocol::{
    ControlCommand, FeedbackKind, active_report_frame, control_frame, enable_frame,
    param_write_u8_frame, stop_frame,
};

use super::health::{MotorFaultCause, ThermalHealth, classify_feedback};
use super::velocity::MotorVelocityFilter;
use super::{Feedback, FirmwareVersion, MotorSpec};
use crate::config::MotorVelocityFilterConfig;
use crate::domain::{DeviceStatus, GroupName, ImpedanceCommand, MotorTelemetry, TelemetryPayload};
use crate::hardware::can::{
    BusError, BusHandle, CanFrame, FeedbackWindow, PendingBatch, PeriodicControl,
};
use crate::hardware::lifecycle::{DeviceLifecycle, DeviceState};
use crate::telemetry::Telemetry;

const RUN_MODE_INDEX: u16 = 0x7005;
const IMPEDANCE_RUN_MODE: u8 = 0;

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

struct OperatingFeedback {
    since: Instant,
    /// When each frame kind first showed the operating mode.
    confirmed: HashMap<FeedbackKind, Instant>,
}

impl OperatingFeedback {
    /// Until its kind shows the operating mode, a frame may carry the mode from before enable.
    /// One feedback timeout after another kind showed that mode, such a frame would be too old,
    /// so its mode counts.
    fn predates_enable(&self, kind: FeedbackKind, received: Instant, timeout: Duration) -> bool {
        !self.confirmed.contains_key(&kind)
            && self
                .confirmed
                .values()
                .all(|&confirmed| received.saturating_duration_since(confirmed) < timeout)
    }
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
    latest: Option<TimedFeedback>,
    firmware: FirmwareDiscovery,
    operating: Option<OperatingFeedback>,
    current_fault: Option<MotorFault>,
    latched_fault: Option<MotorFault>,
}

impl FeedbackState {
    fn refresh(&mut self, window: FeedbackWindow) {
        if self.window != window {
            self.window = window;
            self.latest = None;
            self.firmware = FirmwareDiscovery::default();
            self.operating = None;
            self.filter.reset();
        }
    }
}

pub(crate) struct MotorRecovery<'a> {
    state: RwLockWriteGuard<'a, FeedbackState>,
    pub(crate) feedback: Feedback,
}

impl MotorRecovery<'_> {
    pub(crate) fn clear_latched_fault(&mut self) {
        self.state.latched_fault = None;
    }
}

pub(super) struct FeedbackProcessingConfig {
    pub(super) timeout: Duration,
    pub(super) velocity_filter: MotorVelocityFilterConfig,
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
    feedback: Arc<RwLock<FeedbackState>>,
    monitoring_request: Arc<Mutex<Option<MonitoringRequest>>>,
    periodic_reporting: Arc<Mutex<bool>>,
    thermal_health: Arc<Mutex<ThermalHealth>>,
    feedback_timeout: Duration,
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
        feedback_processing: FeedbackProcessingConfig,
        lifecycle: DeviceLifecycle,
        telemetry: Telemetry,
    ) -> Self {
        Self {
            spec,
            group,
            bus,
            feedback: Arc::new(RwLock::new(FeedbackState {
                window: FeedbackWindow::INITIAL,
                filter: MotorVelocityFilter::new(
                    feedback_processing.velocity_filter.cutoff_hz,
                    feedback_processing.timeout,
                ),
                latest: None,
                firmware: FirmwareDiscovery::default(),
                operating: None,
                current_fault: None,
                latched_fault: None,
            })),
            monitoring_request: Arc::new(Mutex::new(None)),
            periodic_reporting: Arc::new(Mutex::new(true)),
            thermal_health: Arc::new(Mutex::new(ThermalHealth::default())),
            feedback_timeout: feedback_processing.timeout,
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
            if let Some(sample) = state.latest {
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
        state.latest.filter(|feedback| {
            self.bus
                .feedback_window()
                .is_some_and(|window| window == state.window && window.accepts(feedback.received))
        })
    }

    pub(crate) fn control_fault(&self) -> Option<MotorFault> {
        let state = self.feedback.read();
        if self.bus.feedback_window() != Some(state.window)
            || (state.window != FeedbackWindow::INITIAL && state.latest.is_none())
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
        !operating.confirmed.is_empty()
            && self.bus.feedback_window() == Some(state.window)
            && state.latched_fault.is_none()
            && self.lifecycle.state().is_online()
            && state.latest.is_some_and(|feedback| {
                feedback.received >= operating.since
                    && feedback.received.elapsed() <= self.feedback_timeout
            })
    }

    pub(crate) fn recovery_feedback(&self) -> Option<MotorRecovery<'_>> {
        let state = self.feedback.write();
        let latest = state.latest?;
        if self.bus.feedback_window() != Some(state.window)
            || !self.bus.status().state.is_online()
            || !self.lifecycle.state().is_online()
            || state.current_fault.is_some()
            || latest.received.elapsed() > self.feedback_timeout
        {
            return None;
        }
        Some(MotorRecovery {
            state,
            feedback: latest.value,
        })
    }

    pub(crate) fn configure_enable(&self) -> Result<()> {
        let window = self.verified_model_window()?;
        *self.periodic_reporting.lock() = true;
        *self.monitoring_request.lock() = None;
        {
            let mut state = self.feedback.write();
            state.latest = None;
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
            confirmed: HashMap::new(),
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

    /// Publishes a fault when it starts, not on every frame that still shows it: a detail such
    /// as the feedback position changes with each frame, and republishing it would flood the
    /// health stream for as long as the motor stays faulted.
    fn mark_fault(&self, state: &mut FeedbackState, fault: MotorFault) {
        let ongoing = self.lifecycle.state() == DeviceState::Fault
            && state
                .current_fault
                .as_ref()
                .is_some_and(|current| current.cause == fault.cause);
        if !ongoing {
            self.lifecycle.enter_fault(fault.detail.clone());
        }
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
        let stale_for = match state.latest {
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
            if state.latest.is_some_and(|previous| {
                received.saturating_duration_since(previous.received) > self.feedback_timeout
            }) {
                state.firmware = FirmwareDiscovery::default();
            }
            let published_velocity = state.filter.apply(value.velocity, received);
            state.latest = Some(TimedFeedback {
                value,
                published_velocity,
                received,
            });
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

        if matches!(fault, Some((MotorFaultCause::ModeStatus, _)))
            && operating.as_ref().is_some_and(|operating| {
                operating.predates_enable(value.kind, received, self.feedback_timeout)
            })
        {
            return;
        }

        if let Some((cause, detail)) = fault {
            let fault = MotorFault { cause, detail };
            if operating.is_some() {
                state.latched_fault.get_or_insert_with(|| fault.clone());
            }
            self.mark_fault(state, fault);
        } else if received.elapsed() >= self.feedback_timeout {
            self.check_feedback_age(state);
        } else {
            if let Some(operating) = operating {
                operating.confirmed.entry(value.kind).or_insert(received);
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

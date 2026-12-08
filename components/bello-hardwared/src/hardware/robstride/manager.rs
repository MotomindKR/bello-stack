use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{Result, anyhow};
use robstride_protocol::{feedback_motor_id, frame_target, parse_feedback};
use tracing::error;

use super::controller::{
    ControlBatcher, FeedbackHistory, FeedbackProcessingConfig, MotorController, TimedFeedback,
};
use crate::config::ResolvedTopology;
use crate::domain::{DeviceState, DeviceStatus, MotorAddress, MotorName};
use crate::hardware::can::{BusManager, ReceivedFrame};
use crate::hardware::lifecycle::DeviceLifecycle;
use crate::telemetry::Telemetry;

pub(crate) struct MotorManager {
    controllers: HashMap<MotorName, MotorController>,
    shutdown: Arc<AtomicBool>,
    thread: Option<thread::JoinHandle<()>>,
}

impl MotorManager {
    pub(crate) fn start(
        topology: &ResolvedTopology,
        buses: &BusManager,
        telemetry: Telemetry,
    ) -> Result<Self> {
        let mut controllers = HashMap::new();
        let mut addresses = HashMap::new();
        let groups: HashMap<_, _> = topology.groups().collect();
        let control_batchers: HashMap<_, _> = topology
            .groups()
            .map(|(name, group)| {
                (
                    name.clone(),
                    Arc::new(ControlBatcher::new(
                        name.clone(),
                        group.motors.len(),
                        group.period(),
                    )),
                )
            })
            .collect();
        for (name, motor) in topology.motors() {
            let group = groups[&motor.group];
            let bus = buses.handle(&motor.spec.address.bus)?;
            let lifecycle = DeviceLifecycle::new(
                format!("motor/{name}"),
                DeviceState::Starting,
                format!("starting Robstride motor on {}", motor.spec.address.bus),
                telemetry.clone(),
            );
            lifecycle.mark_connecting("waiting for healthy motor feedback");
            let controller = MotorController::new(
                motor.spec.clone(),
                motor.group.clone(),
                bus,
                control_batchers
                    .get(&motor.group)
                    .expect("resolved motor group has a control batcher")
                    .clone(),
                FeedbackProcessingConfig {
                    timeout: group.feedback_timeout,
                    velocity_filter: topology.motor_velocity_filter(),
                    history_window: if group.mechanical.is_dual_crank_motor(name) {
                        group.dual_crank_feedback_history()
                    } else {
                        Duration::ZERO
                    },
                },
                lifecycle,
                telemetry.clone(),
            );
            addresses.insert(motor.spec.address.clone(), controller.clone());
            controllers.insert(name.clone(), controller);
        }

        let shutdown = Arc::new(AtomicBool::new(false));
        let worker_stop = shutdown.clone();
        let frames = buses.frames();
        let worker_controllers = addresses;
        let health_period = health_scan_period(
            groups
                .values()
                .map(|group| group.feedback_timeout)
                .min()
                .expect("resolved topology has at least one motor group"),
        );
        let thread = thread::Builder::new()
            .name("robstride-rx".into())
            .spawn(move || {
                let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    let mut next_health = Instant::now();
                    while !worker_stop.load(Ordering::Acquire) {
                        match frames
                            .recv_timeout(next_health.saturating_duration_since(Instant::now()))
                        {
                            Ok(received) => route_feedback(&worker_controllers, received),
                            Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
                            Err(crossbeam_channel::RecvTimeoutError::Disconnected) => break,
                        }
                        if Instant::now() >= next_health {
                            for controller in worker_controllers.values() {
                                controller.sync_bus();
                                controller.check_feedback_watchdog();
                            }
                            next_health = Instant::now() + health_period;
                        }
                    }
                }));
                if result.is_err() || !worker_stop.load(Ordering::Acquire) {
                    for controller in worker_controllers.values() {
                        controller
                            .lifecycle()
                            .enter_fault("Robstride feedback dispatcher stopped unexpectedly");
                    }
                }
            })?;
        Ok(Self {
            controllers,
            shutdown,
            thread: Some(thread),
        })
    }

    pub(crate) fn controller(&self, name: &MotorName) -> Result<MotorController> {
        self.controllers
            .get(name)
            .cloned()
            .ok_or_else(|| anyhow!("unknown motor {name}"))
    }

    pub(crate) fn status(&self, name: &MotorName) -> Option<DeviceStatus> {
        self.controllers.get(name).map(MotorController::status)
    }

    pub(crate) fn feedback(&self, name: &MotorName) -> Option<TimedFeedback> {
        self.controllers
            .get(name)
            .and_then(MotorController::feedback)
    }

    pub(crate) fn feedback_history(&self, name: &MotorName) -> Option<FeedbackHistory> {
        self.controllers
            .get(name)
            .map(MotorController::feedback_history)
    }
}

impl Drop for MotorManager {
    fn drop(&mut self) {
        self.shutdown.store(true, Ordering::Release);
        if let Some(thread) = self.thread.take()
            && thread.join().is_err()
        {
            error!("Robstride feedback worker panicked during shutdown");
        }
        for controller in self.controllers.values() {
            controller.lifecycle().shutdown("motor controller stopped");
        }
    }
}

fn health_scan_period(minimum_feedback_timeout: Duration) -> Duration {
    (minimum_feedback_timeout / 4).clamp(Duration::from_millis(1), Duration::from_millis(20))
}

fn route_feedback(controllers: &HashMap<MotorAddress, MotorController>, received: ReceivedFrame) {
    let frame = received.frame.into();
    let Some(motor_id) = feedback_motor_id(&frame) else {
        return;
    };
    let address = MotorAddress {
        bus: received.bus,
        id: motor_id,
    };
    let Some(controller) = controllers.get(&address) else {
        return;
    };
    if !controller.accepts_feedback_target(frame_target(&frame)) {
        return;
    }
    if let Some(version) = robstride_protocol::firmware_version_reply(&frame) {
        controller.record_version(version, received.received);
    } else if let Some(feedback) = parse_feedback(&frame, controller.spec.params) {
        controller.record_received_feedback(feedback, received.received);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn health_scan_tracks_feedback_timeout_with_bounds() {
        assert_eq!(
            health_scan_period(Duration::from_millis(40)),
            Duration::from_millis(10)
        );
        assert_eq!(
            health_scan_period(Duration::from_millis(1)),
            Duration::from_millis(1)
        );
        assert_eq!(
            health_scan_period(Duration::from_secs(1)),
            Duration::from_millis(20)
        );
    }
}

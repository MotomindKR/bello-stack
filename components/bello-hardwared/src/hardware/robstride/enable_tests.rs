use std::path::Path;
use std::thread;
use std::time::{Duration, Instant};

use bello_sim_can::{SimBus, SimSocket};
use robstride_protocol::{Feedback, Frame, Request, feedback_frame, parse_request};

use super::{MotorController, MotorFaultCause, MotorManager};
use crate::config::{BusTransportConfig, Config, ResolvedTopology};
use crate::domain::MotorName;
use crate::domain::{DeviceState, TelemetryPayload};
use crate::hardware::can::BusManager;
use crate::telemetry::Telemetry;

const HOST: u8 = 0xfd;
const REPLY: u32 = 2;
const REPORT: u32 = 24;
const FEEDBACK_TIMEOUT: Duration = Duration::from_secs(1);

#[test]
fn report_built_before_enable_does_not_fault_a_ready_motor() {
    let motor = EnabledMotor::start((23130, 23131));
    motor.receive(&[(REPLY, 0), (REPLY, 2)]);
    motor.assert_ready();
    motor.receive(&[(REPORT, 0)]);
    motor.assert_ready();
    motor.receive(&[(REPORT, 2)]);
    motor.assert_ready();
}

#[test]
fn report_that_never_shows_the_operating_mode_latches_after_the_feedback_timeout() {
    let motor = EnabledMotor::start((23160, 23161));
    motor.receive(&[(REPLY, 2), (REPORT, 0)]);
    motor.assert_ready();
    // A gap longer than the feedback timeout would restart firmware identification.
    let deadline = Instant::now() + FEEDBACK_TIMEOUT;
    while Instant::now() < deadline {
        thread::sleep(FEEDBACK_TIMEOUT / 50);
        motor.receive(&[(REPORT, 0)]);
    }
    motor.receive(&[(REPORT, 0), (REPLY, 2)]);
    motor.assert_latched_mode_fault();
}

#[test]
fn report_that_leaves_the_operating_mode_latches_a_fault() {
    let motor = EnabledMotor::start((23140, 23141));
    motor.receive(&[(REPLY, 0), (REPLY, 2), (REPORT, 2), (REPORT, 0), (REPLY, 2)]);
    motor.assert_latched_mode_fault();
}

#[test]
fn reply_that_leaves_the_operating_mode_latches_a_fault() {
    let motor = EnabledMotor::start((23150, 23151));
    motor.receive(&[(REPLY, 0), (REPLY, 2), (REPLY, 0), (REPORT, 2)]);
    motor.assert_latched_mode_fault();
}

#[test]
fn motor_held_outside_its_safe_range_publishes_each_excursion_once() {
    let motor = EnabledMotor::start((23170, 23171));
    let mut events = motor.telemetry.subscribe();
    for step in 0..20 {
        motor.receive_at(&[(REPORT, 2)], 1.2 + f64::from(step) * 0.01);
    }
    motor.receive_at(&[(REPORT, 2)], 0.0);
    motor.receive_at(&[(REPORT, 2)], -1.3);
    let mut faults = Vec::new();
    while let Ok(event) = events.try_recv() {
        if let TelemetryPayload::Health(health) = event.payload
            && health.component == "motor/motor"
            && health.status.state == DeviceState::Fault
        {
            faults.push(health.status.detail);
        }
    }
    assert_eq!(faults.len(), 2, "one fault per excursion: {faults:?}");
    assert!(
        faults[0].starts_with("feedback position 1.19"),
        "{faults:?}"
    );
    assert!(
        faults[1].starts_with("feedback position -1.30"),
        "{faults:?}"
    );
}

struct EnabledMotor {
    controller: MotorController,
    simulator: SimSocket,
    telemetry: Telemetry,
    _motors: MotorManager,
    _buses: BusManager,
}

impl EnabledMotor {
    fn start((daemon_port, simulator_port): (u16, u16)) -> Self {
        let sim_bus = SimBus {
            daemon_port,
            simulator_port,
        };
        let mut config: Config = serde_yaml::from_str(&format!(
            r#"
simulation: true
buses:
  - {{ name: can, transport: {{ type: sim, daemon_port: 1, simulator_port: 2 }} }}
motors:
  - {{ name: motor, coordinate: direct_joint, bus: can, id: 1, model: RS_03,
      limits: {{ position_min: -1, position_max: 1 }},
      health: {{ safe_position_min: -1, safe_position_max: 1 }} }}
motor_groups:
  - {{ name: test, motors: [motor], feedback_timeout_ms: {} }}
"#,
            FEEDBACK_TIMEOUT.as_millis()
        ))
        .unwrap();
        config.buses[0].transport = BusTransportConfig::Sim(sim_bus);
        config.robot_description =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/transmissions.urdf");
        let topology = ResolvedTopology::resolve(config).unwrap();
        let telemetry = Telemetry::new(64);
        let simulator = sim_bus.open_simulator().unwrap();
        simulator
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        let buses = BusManager::start(&topology, telemetry.clone()).unwrap();
        let motors = MotorManager::start(&topology, &buses, telemetry.clone()).unwrap();
        let controller = motors.controller(&MotorName::from("motor")).unwrap();
        let motor = Self {
            controller,
            simulator,
            telemetry,
            _motors: motors,
            _buses: buses,
        };

        while !matches!(
            parse_request(&motor.simulator.recv().unwrap()),
            Some(Request::ActiveReport { enabled: true, .. })
        ) {}
        motor.receive(&[(REPORT, 0)]);
        let query = robstride_protocol::firmware_version_request(HOST, 1);
        while motor.simulator.recv().unwrap() != query {}
        motor
            .simulator
            .send(Frame {
                id: (2 << 24) | (1 << 8) | u32::from(HOST),
                data: [0, 0xc4, 0x56, 0, 3, 0, 1, 0],
            })
            .unwrap();
        wait_until(|| motor.controller.verified_model_window().is_ok());
        motor.controller.configure_enable().unwrap();
        motor
    }

    // Sends one frame per (communication type, mode status) pair and waits
    // until the controller has handled the last one.
    fn receive(&self, frames: &[(u32, u8)]) {
        self.receive_at(frames, 0.0);
    }

    fn receive_at(&self, frames: &[(u32, u8)], position: f64) {
        let mut temperature = self
            .controller
            .feedback()
            .map_or(30.0, |sample| sample.value.temperature);
        for &(comm_type, mode_status) in frames {
            // Each frame carries a new temperature so the wait below can see it was
            // handled; cycling keeps it far below the temperature fault limit.
            temperature = 30.0 + (temperature - 29.0) % 20.0;
            let mut frame = feedback_frame(
                HOST,
                Feedback {
                    motor_id: 1,
                    mode_status,
                    temperature,
                    position,
                    ..Feedback::default()
                },
                self.controller.spec.params,
            );
            frame.id = (comm_type << 24) | (frame.id & 0x00ff_ffff);
            self.simulator.send(frame).unwrap();
        }
        wait_until(|| {
            self.controller
                .feedback()
                .is_some_and(|sample| sample.value.temperature == temperature)
        });
    }

    fn assert_ready(&self) {
        let fault = self.controller.control_fault().map(|fault| fault.detail);
        assert_eq!(fault, None);
        assert!(self.controller.feedback_ready());
    }

    fn assert_latched_mode_fault(&self) {
        assert_eq!(
            self.controller.control_fault().map(|fault| fault.cause),
            Some(MotorFaultCause::ModeStatus)
        );
        assert!(!self.controller.feedback_ready());
    }
}

fn wait_until(mut predicate: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(2);
    while !predicate() {
        assert!(Instant::now() < deadline, "condition was not met in time");
        thread::sleep(Duration::from_millis(1));
    }
}

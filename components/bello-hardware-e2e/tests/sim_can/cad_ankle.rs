use std::collections::BTreeMap;
use std::fs;
use std::io::ErrorKind;
use std::path::Path;
use std::time::Duration;

use anyhow::{Context, Result};
use bello_hardware_api::{
    AcquireLeaseResponse, CommandResult, GroupCause, GroupState, MotorCommand,
    StreamCommandsRequest,
};
use bello_robot_description::{CoordinateState, KinematicModel};
use bello_sim_can::SimSocket;
use robstride_emulator::emulator::{Emulator, MotorState};
use robstride_protocol::{ControlCommand, MotorParams, feedback_motor_id, parse_control};
use tokio::sync::{mpsc, watch};
use tokio::task::JoinSet;
use tokio::time::{Instant, sleep, timeout};
use tokio_stream::wrappers::ReceiverStream;

use super::support::{
    config,
    process::ManagedProcess,
    scenario::{self, HardwareClient},
};

#[path = "cad_ankle/joint_control.rs"]
mod joint_control;

const GROUP: &str = "lower_body";
const MOTORS: [(&str, u8); 4] = [
    ("left_ankle_motor_1", 65),
    ("left_ankle_motor_2", 66),
    ("right_ankle_motor_1", 75),
    ("right_ankle_motor_2", 76),
];
// Command coordinates and support points read from the CAD MuJoCo fixture at
// left pitch/roll [-0.15, 0.17] and right pitch/roll [0.23, -0.13] radians.
const MIXED: [f64; 4] = [0.3655290667, 0.0583559277, -0.3950059626, 0.0711124748];
const SUPPORT: [[f64; 3]; 2] = [
    [0.0551681295, 0.1357597469, -0.3243221380],
    [0.0409770149, -0.1342964633, -0.3334220423],
];
// One delayed shaft during a 0° to 1° pitch step at 14.9° roll reads as 15.317° roll.
const STAGGERED_FEEDBACK: [f64; 4] = [0.3257735777, 0.3428304922, 0.0, 0.0];
const LEFT_ROLL_20_DEG: [f64; 4] = [0.4406771354, 0.4361267397, MIXED[2], MIXED[3]];
const UNREACHABLE: [f64; 4] = [1.2, 1.2, MIXED[2], MIXED[3]];
const REFERENCE_VELOCITY: f64 = 1.0;

#[derive(Clone, Copy)]
struct FixtureFeedback {
    position: [f64; 4],
    velocity: [f64; 4],
    missing: Option<u8>,
}

impl FixtureFeedback {
    fn stationary(position: [f64; 4]) -> Self {
        Self {
            position,
            velocity: [0.0; 4],
            missing: None,
        }
    }
}

struct AnkleFixture {
    hardwared: ManagedProcess,
    endpoint: String,
    feedback: watch::Sender<FixtureFeedback>,
    observed_commands: mpsc::UnboundedReceiver<ControlCommand>,
    _peers: JoinSet<Result<()>>,
    _directory: tempfile::TempDir,
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn passes_cad_ankle_references_and_faults_on_unsafe_feedback() -> Result<()> {
    let mut fixture = AnkleFixture::spawn(
        22440,
        FixtureFeedback::stationary(STAGGERED_FEEDBACK),
        "periodic",
        300,
        false,
        100,
    )?;
    let feedback = &fixture.feedback;
    let observed_commands = &mut fixture.observed_commands;
    let urdf = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../bello-robot-description/tests/fixtures/bello_mini_ankles.urdf");
    let kinematics = KinematicModel::load(
        &urdf,
        "base",
        "left_ankle_roll_link",
        "right_ankle_roll_link",
    )?;
    let mut client = connect(&mut fixture.hardwared, &fixture.endpoint).await?;
    let lease = start(&client, LEFT_ROLL_20_DEG).await?;
    let ids = MOTORS.map(|(_, id)| id);
    expect_can_references(observed_commands, &ids, &LEFT_ROLL_20_DEG).await?;
    let (submit, commands) = mpsc::channel(1);
    let mut replies = client
        .stream_commands(ReceiverStream::new(commands))
        .await?
        .into_inner();
    let send = |sequence, position| {
        submit.send(StreamCommandsRequest {
            group: GROUP.into(),
            lease_token: lease.token.clone(),
            sequence,
            valid_for_ms: 500,
            commands: targets(position),
        })
    };
    send(2, UNREACHABLE).await?;
    scenario::require_accepted(&mut replies, 2).await?;
    expect_can_references(observed_commands, &ids[..2], &UNREACHABLE[..2]).await?;
    send(3, [-1.2, UNREACHABLE[1], MIXED[2], MIXED[3]]).await?;
    scenario::require_command_result(&mut replies, 3, CommandResult::Unsafe).await?;
    feedback.send(FixtureFeedback {
        missing: Some(66),
        ..FixtureFeedback::stationary(STAGGERED_FEEDBACK)
    })?;
    wait_for_fault(&client, GroupCause::StaleFeedback).await?;
    drop(replies);
    drop(submit);
    drop(client);

    feedback.send(FixtureFeedback::stationary(MIXED))?;
    fixture.hardwared.restart()?;
    let client = connect(&mut fixture.hardwared, &fixture.endpoint).await?;
    start(&client, MIXED).await?;
    verify_feet(&client, &kinematics).await?;
    feedback.send(FixtureFeedback::stationary(LEFT_ROLL_20_DEG))?;
    wait_for_fault(&client, GroupCause::SafePosition).await?;
    Ok(())
}

impl AnkleFixture {
    fn spawn(
        port: u16,
        initial_feedback: FixtureFeedback,
        command_transmission: &str,
        command_refresh_rate_hz: u16,
        periodic_feedback: bool,
        command_timeout_ms: u64,
    ) -> Result<Self> {
        let buses = [
            super::sim::bus(port + 1, port + 2),
            super::sim::bus(port + 3, port + 4),
        ];
        let ports = buses.map(super::sim::ports);
        let listen = config::loopback(port);
        let endpoint = format!("http://{listen}");
        let directory = tempfile::tempdir()?;
        let deployment = directory.path().join("hardwared.yaml");
        let hardware = directory.path().join("hardware.yaml");
        let mini = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../descriptions/bello_mini/urdf/bello_mini.urdf");
        let [can0, can1] = &ports;
        fs::write(
            &deployment,
            format!(
                "description: hardware.yaml\ngrpc:\n  listen: [{{type: tcp, address: {listen}}}]\n  maximum_lease_ms: 10000\nbus_transports:\n  can0: {{type: sim, {can0}}}\n  can1: {{type: sim, {can1}}}\nenabled_groups: [{GROUP}]\n",
            ),
        )?;
        let mut hardware_yaml = format!(
            "robot_description: {}\nlogical_buses:\n  - {{name: can0, host_id: 0, bitrate: 1000000}}\n  - {{name: can1, host_id: 0, bitrate: 1000000}}\nmotors:\n",
            mini.display(),
        );
        for (index, (name, id)) in MOTORS.into_iter().enumerate() {
            hardware_yaml.push_str(&format!(
                "  - {{name: {name}, coordinate: {name}, bus: can{}, id: {id}, model: RS_02, direction: -1, limits: {{torque_abs: 4.0}}, command_policy: {{maximum_position_step: 2.0, limit: reject, position_step: reject}}}}\n",
                index / 2,
            ));
        }
        let motor_names = MOTORS.map(|(name, _)| name).join(", ");
        hardware_yaml.push_str(&format!(
            "motor_groups:\n  - name: {GROUP}\n    motors: [{motor_names}]\n    control_rate_hz: 300\n    command_transmission: {command_transmission}\n    command_refresh_rate_hz: {command_refresh_rate_hz}\n    periodic_feedback_during_control: {periodic_feedback}\n    command_timeout_ms: {command_timeout_ms}\n",
        ));
        fs::write(&hardware, hardware_yaml)?;

        let (feedback, observed) = watch::channel(initial_feedback);
        let (applied, observed_commands) = mpsc::unbounded_channel();
        let mut peers = JoinSet::new();
        for (index, (bus, ports)) in buses.into_iter().zip(ports).enumerate() {
            let emulator =
                config::group_emulator(&hardware, GROUP, &format!("can{index}"), &ports)?;
            peers.spawn(emulate_ankles(
                bus.open_simulator()?,
                emulator,
                index * 2,
                observed.clone(),
                applied.clone(),
            ));
        }
        let hardwared = ManagedProcess::spawn(
            "bello-hardwared",
            env!("CARGO_BIN_EXE_hardwared-e2e-fixture"),
            [&deployment],
        )?;
        Ok(Self {
            hardwared,
            endpoint,
            feedback,
            observed_commands,
            _peers: peers,
            _directory: directory,
        })
    }
}

async fn expect_can_references(
    observed: &mut mpsc::UnboundedReceiver<ControlCommand>,
    ids: &[u8],
    expected: &[f64],
) -> Result<()> {
    let mut pending = ids
        .iter()
        .copied()
        .zip(expected.iter().copied())
        .collect::<BTreeMap<_, _>>();
    timeout(Duration::from_millis(250), async {
        while !pending.is_empty() {
            let command = observed
                .recv()
                .await
                .context("CAN command observation ended")?;
            if pending
                .get(&command.motor_id)
                .is_some_and(|goal| (-command.position - goal).abs() < 0.0004)
            {
                assert!(
                    (-command.velocity - REFERENCE_VELOCITY).abs() < 0.002,
                    "{command:?}"
                );
                pending.remove(&command.motor_id);
            }
        }
        Ok::<_, anyhow::Error>(())
    })
    .await
    .context("waiting for shaft targets on simulated CAN")?
}

async fn emulate_ankles(
    socket: SimSocket,
    mut emulator: Emulator,
    first: usize,
    state: watch::Receiver<FixtureFeedback>,
    applied: mpsc::UnboundedSender<ControlCommand>,
) -> Result<()> {
    socket.set_nonblocking(true)?;
    // Decode in raw shaft coordinates so the test sees the configured direction on the wire.
    let wire_params = MotorParams::for_model("RS_02", 1).expect("known model");
    let mut last = Instant::now();
    loop {
        let sample = *state.borrow();
        for (index, (_, id)) in MOTORS.iter().enumerate().skip(first).take(2) {
            emulator.set_motor_state(
                *id,
                MotorState {
                    position: sample.position[index],
                    velocity: sample.velocity[index],
                    torque: 0.0,
                },
            )?;
        }
        loop {
            match socket.recv() {
                Ok(frame) => {
                    if let Some(command) = parse_control(&frame, wire_params) {
                        applied.send(command)?;
                    }
                    emulator.handle(frame);
                }
                Err(error) if error.kind() == ErrorKind::WouldBlock => break,
                Err(error) => return Err(error.into()),
            }
        }
        let now = Instant::now();
        for pending in emulator.advance_feedback(now - last) {
            if sample.missing.is_none() || feedback_motor_id(&pending.frame) != sample.missing {
                socket.send(pending.frame)?;
            }
        }
        last = now;
        sleep(Duration::from_millis(1)).await;
    }
}

async fn connect(process: &mut ManagedProcess, endpoint: &str) -> Result<HardwareClient> {
    let wait = Duration::from_secs(4);
    let client = scenario::poll_until(wait, async || {
        process.ensure_running()?;
        Ok(HardwareClient::connect(endpoint.to_owned()).await.ok())
    })
    .await?;
    scenario::poll_until(wait, async || {
        let inventory = scenario::inventory(&client).await?;
        Ok((inventory.motors.len() == MOTORS.len()
            && inventory.motors.iter().all(|motor| {
                motor
                    .status
                    .as_ref()
                    .is_some_and(|status| status.state() == bello_hardware_api::DeviceState::Online)
            }))
        .then_some(()))
    })
    .await
    .context("waiting for four CAD ankle motors")?;
    Ok(client)
}

fn targets(position: [f64; 4]) -> Vec<MotorCommand> {
    MOTORS
        .into_iter()
        .zip(position)
        .map(|((name, _), position)| MotorCommand {
            motor_name: name.into(),
            position,
            velocity: REFERENCE_VELOCITY,
            kp: 20.0,
            kd: 1.0,
            ..Default::default()
        })
        .collect()
}

async fn start(client: &HardwareClient, position: [f64; 4]) -> Result<AcquireLeaseResponse> {
    let lease = scenario::acquire(client, GROUP, "cad-ankles-e2e", 10_000).await?;
    assert_eq!(scenario::enable(client, &lease).await?, GroupState::Damped);
    let state = scenario::start_control(client, &lease, 500, targets(position)).await?;
    assert_eq!(state, GroupState::Running);
    Ok(lease)
}

async fn verify_feet(client: &HardwareClient, kinematics: &KinematicModel) -> Result<()> {
    let coordinates = scenario::state_frame_when(client, Duration::from_secs(1), |frame| {
        let coordinates: BTreeMap<_, _> = frame
            .motors
            .into_iter()
            .map(|motor| {
                (
                    motor.motor_name,
                    CoordinateState {
                        position: motor.position,
                        velocity: motor.velocity,
                    },
                )
            })
            .collect();
        MOTORS
            .into_iter()
            .zip(MIXED)
            .all(|((name, _), expected)| {
                coordinates
                    .get(name)
                    .is_some_and(|sample| (sample.position - expected).abs() < 0.0004)
            })
            .then_some(coordinates)
    })
    .await
    .context("waiting for mixed-position CAN feedback")?;
    for (foot, expected) in kinematics.feet(&coordinates)?.into_iter().zip(SUPPORT) {
        assert!(
            foot.position
                .iter()
                .zip(expected)
                .all(|(actual, expected)| (actual - expected).abs() < 0.0001),
            "{}",
            foot.position
        );
    }
    Ok(())
}

async fn wait_for_fault(client: &HardwareClient, cause: GroupCause) -> Result<()> {
    let fault = scenario::state_frame_when(client, Duration::from_secs(1), |frame| {
        frame
            .groups
            .into_iter()
            .find(|group| group.state() == GroupState::Fault)
    })
    .await
    .context("waiting for CAD ankle group fault")?;
    assert_eq!(fault.cause(), cause, "{}", fault.detail);
    Ok(())
}

use std::collections::BTreeMap;
use std::fs;
use std::io::ErrorKind;
use std::path::Path;
use std::time::Duration;

use anyhow::{Context, Result};
use bello_hardware_api::{
    AcquireLeaseResponse, CommandResult, GroupCause, GroupState, MotorCommand, StateGroup,
    StreamCommandsRequest,
};
use bello_robot_description::{CoordinateState, KinematicModel};
use bello_sim_can::SimBus;
use robstride_emulator::emulator::{Emulator, MotorState};
use robstride_protocol::{ControlCommand, feedback_motor_id};
use tokio::sync::{mpsc, watch};
use tokio::task::JoinSet;
use tokio::time::{Instant, sleep, timeout};
use tokio_stream::wrappers::ReceiverStream;

use super::support::{
    config,
    process::ManagedProcess,
    scenario::{self, HardwareClient},
};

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
const LEFT_ROLL_20_DEG: [f64; 4] = [0.4406771354, 0.4361267397, MIXED[2], MIXED[3]];
// CAD shaft positions at 14.9° left roll and 0° / 1° left pitch.
const NEAR_STOP_START: [f64; 4] = [0.3257735777, 0.3244170132, 0.0, 0.0];
const NEAR_STOP_FINISH: [f64; 4] = [0.3073536052, 0.3428304922, 0.0, 0.0];
const UNREACHABLE: [f64; 4] = [1.2, 1.2, MIXED[2], MIXED[3]];
const REFERENCE_VELOCITY: f64 = 1.0;

#[derive(Clone, Copy)]
struct FixtureFeedback {
    position: [f64; 4],
    missing: Option<u8>,
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn passes_cad_ankle_references_and_faults_on_unsafe_feedback() -> Result<()> {
    let buses = [super::sim::bus(22441, 22442), super::sim::bus(22443, 22444)];
    let ports = buses.map(super::sim::ports);
    let listen = config::loopback(22440);
    let endpoint = format!("http://{listen}");
    let directory = tempfile::tempdir()?;
    let deployment = directory.path().join("hardwared.yaml");
    let hardware = directory.path().join("hardware.yaml");
    let urdf = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../bello-robot-description/tests/fixtures/bello_mini_ankles.urdf");
    let kinematics = KinematicModel::load(
        &urdf,
        "base",
        "left_ankle_roll_link",
        "right_ankle_roll_link",
    )?;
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
            "  - {{name: {name}, coordinate: {name}, bus: can{}, id: {id}, model: RS_02, direction: -1, health: {{feedback_position_tolerance: 0.4}}, command_policy: {{maximum_position_step: 2.0, limit: reject, position_step: reject}}}}\n",
            index / 2,
        ));
    }
    let motor_names = MOTORS.map(|(name, _)| name).join(", ");
    hardware_yaml.push_str(&format!(
        "motor_groups:\n  - name: {GROUP}\n    motors: [{motor_names}]\n    control_rate_hz: 300\n    feedback_timeout_ms: {}\n    command_transmission: periodic\n    periodic_feedback_during_control: false\n",
        config::FEEDBACK_TIMEOUT_MS,
    ));
    fs::write(&hardware, hardware_yaml)?;

    let (feedback, observed) = watch::channel(FixtureFeedback {
        position: NEAR_STOP_START,
        missing: None,
    });
    let (applied, mut observed_commands) = mpsc::unbounded_channel();
    let mut peers = JoinSet::new();
    for (index, (bus, ports)) in buses.into_iter().zip(ports).enumerate() {
        let emulator = config::group_emulator(&hardware, GROUP, &format!("can{index}"), &ports)?;
        peers.spawn(emulate_ankles(
            bus,
            emulator,
            index * 2,
            observed.clone(),
            applied.clone(),
        ));
    }
    let mut hardwared = ManagedProcess::spawn(
        "bello-hardwared",
        env!("CARGO_BIN_EXE_hardwared-e2e-fixture"),
        [&deployment],
    )?;
    let mut client = connect(&mut hardwared, &endpoint).await?;
    let lease = start(&client, LEFT_ROLL_20_DEG).await?;
    let ids = MOTORS.map(|(_, id)| id);
    expect_can_references(&mut observed_commands, &ids, &LEFT_ROLL_20_DEG).await?;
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
    expect_can_references(&mut observed_commands, &ids[..2], &UNREACHABLE[..2]).await?;
    send(3, [-1.2, UNREACHABLE[1], MIXED[2], MIXED[3]]).await?;
    scenario::require_command_result(&mut replies, 3, CommandResult::Unsafe).await?;

    let missing = Some(ids[0]);
    feedback.send(FixtureFeedback {
        position: NEAR_STOP_START,
        missing,
    })?;
    sleep(Duration::from_millis(12)).await;
    feedback.send(FixtureFeedback {
        position: NEAR_STOP_FINISH,
        missing,
    })?;
    let staggered = left_feedback_time(&client, [NEAR_STOP_START[0], NEAR_STOP_FINISH[1]]).await?;
    group_after_feedback(&client, staggered).await?;
    feedback.send(FixtureFeedback {
        position: NEAR_STOP_FINISH,
        missing: None,
    })?;
    let resumed = left_feedback_time(&client, [NEAR_STOP_FINISH[0], NEAR_STOP_FINISH[1]]).await?;
    let group = group_after_feedback(&client, resumed).await?;
    assert_eq!(group.state(), GroupState::Running, "{}", group.detail);
    send(4, NEAR_STOP_FINISH).await?;
    scenario::require_accepted(&mut replies, 4).await?;
    expect_can_references(&mut observed_commands, &ids, &NEAR_STOP_FINISH).await?;

    feedback.send(FixtureFeedback {
        position: MIXED,
        missing: None,
    })?;
    verify_feet(&client, &kinematics).await?;
    feedback.send(FixtureFeedback {
        position: MIXED,
        missing: Some(66),
    })?;
    wait_for_fault(&client, GroupCause::StaleFeedback).await?;
    drop(replies);
    drop(submit);
    drop(client);

    feedback.send(FixtureFeedback {
        position: MIXED,
        missing: None,
    })?;
    hardwared.restart()?;
    let client = connect(&mut hardwared, &endpoint).await?;
    let lease = start(&client, MIXED).await?;
    verify_feet(&client, &kinematics).await?;
    feedback.send(FixtureFeedback {
        position: LEFT_ROLL_20_DEG,
        missing: None,
    })?;
    wait_for_fault(&client, GroupCause::SafePosition).await?;
    assert_eq!(scenario::recover(&client, &lease).await?, GroupState::Fault);
    feedback.send(FixtureFeedback {
        position: MIXED,
        missing: None,
    })?;
    verify_feet(&client, &kinematics).await?;
    assert_eq!(scenario::recover(&client, &lease).await?, GroupState::Idle);
    Ok(())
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
                .is_some_and(|goal| (command.position - goal).abs() < 0.0004)
            {
                assert!(
                    (command.velocity - REFERENCE_VELOCITY).abs() < 0.002,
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
    bus: SimBus,
    mut emulator: Emulator,
    first: usize,
    state: watch::Receiver<FixtureFeedback>,
    applied: mpsc::UnboundedSender<ControlCommand>,
) -> Result<()> {
    let socket = bus.open_simulator()?;
    socket.set_nonblocking(true)?;
    let mut reported = [None; 2];
    let mut last = Instant::now();
    loop {
        let sample = *state.borrow();
        for (position, (_, id)) in sample.position[first..first + 2]
            .iter()
            .zip(&MOTORS[first..first + 2])
        {
            emulator.set_motor_state(
                *id,
                MotorState {
                    position: *position,
                    velocity: 0.0,
                    torque: 0.0,
                },
            )?;
        }
        loop {
            match socket.recv() {
                Ok(frame) => emulator.handle(frame),
                Err(error) if error.kind() == ErrorKind::WouldBlock => break,
                Err(error) => return Err(error.into()),
            }
        }
        for (index, (_, id)) in MOTORS[first..first + 2].iter().enumerate() {
            if let Some(command) = emulator.command(*id)?
                && reported[index] != Some(command)
            {
                applied.send(command)?;
                reported[index] = Some(command);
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

async fn left_feedback_time(client: &HardwareClient, [first, second]: [f64; 2]) -> Result<u64> {
    scenario::state_frame_when(client, Duration::from_secs(1), |frame| {
        let receive_time = |name: &str, expected: f64| {
            frame
                .motors
                .iter()
                .find(|motor| {
                    motor.motor_name == name && (motor.position - expected).abs() < 0.0004
                })
                .map(|motor| motor.sample_monotonic_ns)
        };
        Some(receive_time(MOTORS[0].0, first)?.max(receive_time(MOTORS[1].0, second)?))
    })
    .await
    .with_context(|| format!("waiting for left ankle feedback [{first}, {second}]"))
}

async fn group_after_feedback(client: &HardwareClient, feedback_time: u64) -> Result<StateGroup> {
    scenario::state_frame_when(client, Duration::from_secs(1), |frame| {
        frame
            .groups
            .into_iter()
            .find(|group| group.group == GROUP && group.sample_monotonic_ns > feedback_time)
    })
    .await
    .context("waiting for a control tick after the left ankle feedback")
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

use std::collections::BTreeMap;
use std::fs;
use std::io::ErrorKind;
use std::path::Path;
use std::time::Duration;

use anyhow::{Context, Result};
use bello_hardware_api::{
    AcquireLeaseResponse, CommandResult, GetStateFrameRequest, GetStateFrameResponse, GroupCause,
    GroupState, MotorCommand, StartControlRequest, StreamCommandsRequest,
};
use bello_robot_description::{CoordinateState, KinematicModel};
use bello_sim_can::SimBus;
use robstride_emulator::config::Config;
use robstride_emulator::emulator::{Emulator, MotorState};
use robstride_protocol::feedback_motor_id;
use tokio::sync::{mpsc, watch};
use tokio::task::JoinSet;
use tokio::time::{Instant, sleep, timeout};
use tokio_stream::wrappers::ReceiverStream;

use super::support::{self, process::ManagedProcess, scenario::HardwareClient};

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
const UNREACHABLE: [f64; 4] = [1.2, 1.2, MIXED[2], MIXED[3]];

#[derive(Clone, Copy, Default)]
struct FixtureFeedback {
    position: [f64; 4],
    missing: Option<u8>,
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn accepts_mixed_cad_ankle_targets_and_requires_fresh_reachable_feedback() -> Result<()> {
    let buses = [super::sim::bus(22441, 22442), super::sim::bus(22443, 22444)];
    let ports = buses.map(super::sim::ports);
    let listen = support::config::loopback(22440);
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
    let [can0, can1] = ports;
    fs::write(
        &deployment,
        format!(
            "description: hardware.yaml\ngrpc:\n  listen: [{{type: tcp, address: {listen}}}]\n  maximum_lease_ms: 10000\nbus_transports:\n  can0: {{type: sim, {can0}}}\n  can1: {{type: sim, {can1}}}\nenabled_groups: [{GROUP}]\n",
        ),
    )?;
    let mut hardware_yaml = format!(
        "robot_description: {}\nlogical_buses:\n  - {{name: can0, host_id: 0, bitrate: 1000000}}\n  - {{name: can1, host_id: 0, bitrate: 1000000}}\nmotors:\n",
        urdf.display(),
    );
    for (index, (name, id)) in MOTORS.into_iter().enumerate() {
        hardware_yaml.push_str(&format!(
            "  - {{name: {name}, coordinate: {name}, bus: can{}, id: {id}, model: RS_02, direction: -1, command_policy: {{maximum_position_step: 2.0, limit: reject, position_step: reject}}}}\n",
            index / 2,
        ));
    }
    let motor_names = MOTORS.map(|(name, _)| name).join(", ");
    hardware_yaml.push_str(&format!(
        "motor_groups:\n  - name: {GROUP}\n    motors: [{motor_names}]\n    control_rate_hz: 300\n    command_transmission: periodic\n    periodic_feedback_during_control: false\n",
    ));
    fs::write(&hardware, hardware_yaml)?;

    let (feedback, observed) = watch::channel(FixtureFeedback::default());
    let (applied, mut observed_commands) = mpsc::unbounded_channel();
    let mut peers = JoinSet::new();
    for (index, bus) in buses.into_iter().enumerate() {
        peers.spawn(emulate_ankles(
            bus,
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
    let lease = start(&mut client, [0.0; 4]).await?;
    let (submit, commands) = mpsc::channel(1);
    let mut replies = client
        .stream_commands(ReceiverStream::new(commands))
        .await?
        .into_inner();
    for (sequence, position) in [(2, MIXED), (3, UNREACHABLE)] {
        submit
            .send(StreamCommandsRequest {
                group: GROUP.into(),
                lease_token: lease.token.clone(),
                sequence,
                valid_for_ms: 500,
                commands: targets(position),
            })
            .await?;
        if sequence == 2 {
            support::scenario::require_accepted(&mut replies, sequence).await?;
            timeout(Duration::from_millis(250), async {
                for _ in MOTORS {
                    observed_commands
                        .recv()
                        .await
                        .context("CAN command observation ended")?;
                }
                Ok::<_, anyhow::Error>(())
            })
            .await
            .context("waiting for each ankle drive to receive its mixed target")??;
        } else {
            let response = timeout(Duration::from_secs(1), replies.message())
                .await??
                .context("command stream ended")?;
            assert_eq!(response.sequence, sequence);
            assert_eq!(
                response.result(),
                CommandResult::Unsafe,
                "{}",
                response.detail
            );
        }
    }
    feedback.send(FixtureFeedback {
        position: MIXED,
        missing: None,
    })?;
    verify_feet(&mut client, &kinematics).await?;
    feedback.send(FixtureFeedback {
        position: MIXED,
        missing: Some(66),
    })?;
    wait_for_fault(&mut client, GroupCause::StaleFeedback).await?;
    drop(replies);
    drop(submit);
    drop(client);

    feedback.send(FixtureFeedback {
        position: MIXED,
        missing: None,
    })?;
    hardwared.restart()?;
    let mut client = connect(&mut hardwared, &endpoint).await?;
    start(&mut client, MIXED).await?;
    verify_feet(&mut client, &kinematics).await?;
    feedback.send(FixtureFeedback {
        position: UNREACHABLE,
        missing: None,
    })?;
    wait_for_fault(&mut client, GroupCause::SafePosition).await?;
    Ok(())
}

async fn emulate_ankles(
    bus: SimBus,
    first: usize,
    state: watch::Receiver<FixtureFeedback>,
    applied: mpsc::UnboundedSender<u8>,
) -> Result<()> {
    let socket = bus.open_simulator()?;
    socket.set_nonblocking(true)?;
    let mut yaml = format!(
        "interface: {{{}}}\nhost_id: 0\nfeedback_rate_hz: 500\nactuators:\n",
        super::sim::ports(bus),
    );
    for (_, id) in &MOTORS[first..first + 2] {
        yaml.push_str(&format!("  - {{id: {id}, model: RS_02, direction: -1}}\n"));
    }
    let mut emulator = Emulator::new(Config::parse(&yaml)?)?;
    let mut reported = [false; 2];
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
            if !reported[index]
                && emulator
                    .command(*id)?
                    .is_some_and(|command| (command.position - MIXED[first + index]).abs() < 0.0004)
            {
                applied.send(*id)?;
                reported[index] = true;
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
    let client = support::scenario::poll_until(wait, async || {
        process.ensure_running()?;
        Ok(HardwareClient::connect(endpoint.to_owned()).await.ok())
    })
    .await?;
    support::scenario::poll_until(wait, async || {
        let inventory = support::scenario::inventory(&client).await?;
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
            ..Default::default()
        })
        .collect()
}

async fn start(client: &mut HardwareClient, position: [f64; 4]) -> Result<AcquireLeaseResponse> {
    let lease = support::scenario::acquire(client, GROUP, "cad-ankles-e2e", 10_000).await?;
    assert_eq!(
        support::scenario::enable(client, &lease).await?,
        GroupState::Damped
    );
    let transition = client
        .start_control(StartControlRequest {
            group: GROUP.into(),
            lease_token: lease.token.clone(),
            valid_for_ms: 500,
            commands: targets(position),
        })
        .await?
        .into_inner();
    assert_eq!(transition.state(), GroupState::Running);
    Ok(lease)
}

async fn frame(client: &mut HardwareClient) -> Result<GetStateFrameResponse> {
    Ok(client
        .get_state_frame(GetStateFrameRequest::default())
        .await?
        .into_inner())
}

async fn verify_feet(client: &mut HardwareClient, kinematics: &KinematicModel) -> Result<()> {
    let coordinates = support::scenario::poll_until(Duration::from_secs(1), async || {
        let frame = frame(client).await?;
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
        Ok(MOTORS
            .into_iter()
            .zip(MIXED)
            .all(|((name, _), expected)| {
                coordinates
                    .get(name)
                    .is_some_and(|sample| (sample.position - expected).abs() < 0.0004)
            })
            .then_some(coordinates))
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

async fn wait_for_fault(client: &mut HardwareClient, cause: GroupCause) -> Result<()> {
    let fault = support::scenario::poll_until(Duration::from_secs(1), async || {
        Ok(frame(client)
            .await?
            .groups
            .into_iter()
            .find(|group| group.state() == GroupState::Fault))
    })
    .await
    .context("waiting for CAD ankle group fault")?;
    assert_eq!(fault.cause(), cause, "{}", fault.detail);
    Ok(())
}

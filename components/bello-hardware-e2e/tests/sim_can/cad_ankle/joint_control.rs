use std::collections::BTreeSet;
use std::time::Duration;

use anyhow::{Context, Result};
use bello_hardware_api::{
    AcquireLeaseResponse, CommandResult, GroupCause, GroupState, JointCommand, MotorGains,
    StartJointReferenceControlRequest, StreamCommandsRequest, StreamJointReferencesRequest,
};
use robstride_protocol::ControlCommand;
use tokio::sync::mpsc;
use tokio::time::{Instant, sleep_until, timeout, timeout_at};
use tokio_stream::wrappers::ReceiverStream;

use super::{
    AnkleFixture, FixtureFeedback, GROUP, HardwareClient, MIXED, MOTORS, connect, scenario,
};

const JOINTS: [&str; 4] = [
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
];
const START_POSITION: [f64; 4] = [-0.10, 0.10, 0.16, -0.08];
const STREAM_POSITION: [f64; 4] = [0.04, 0.10, -0.12, 0.11];
const INITIAL_FEEDBACK: FixtureFeedback = FixtureFeedback {
    position: MIXED,
    velocity: [-0.46211718, -0.01526024, 0.39174130, 0.10921890],
    missing: None,
};
const MOVED_FEEDBACK: FixtureFeedback = FixtureFeedback {
    position: [-0.00100064, 0.19998254, -0.10223291, -0.02208087],
    velocity: [0.70834949, 0.11339774, -0.32506217, 0.07631531],
    missing: None,
};
// CAD closure in wire polarity (all four drive directions are -1). Position and
// velocity follow the target pose. Only feedforward changes with measured pose.
#[derive(Clone, Copy, Debug)]
struct ShaftTargets {
    position: [f64; 4],
    velocity: [f64; 4],
    torque: [f64; 4],
}
const START: ShaftTargets = ShaftTargets {
    position: [-0.225205, -0.023610, 0.260294, -0.061295],
    velocity: [0.214354, -0.089646, -0.186503, 0.037000],
    torque: [0.836626, -0.237155, 0.464797, -0.916326],
};
const STREAM: ShaftTargets = ShaftTargets {
    position: [-0.084103, -0.164694, -0.258044, -0.015720],
    velocity: [0.213184, -0.088588, -0.187238, 0.037479],
    ..START
};
const MOVED: ShaftTargets = ShaftTargets {
    torque: [0.873896, -0.220674, 0.495945, -0.901352],
    ..STREAM
};
const KP: [f64; 4] = [8.0, 6.0, 10.0, 9.0];
const KD: [f64; 4] = [1.25, 1.1, 0.75, 1.6];
const START_VALID_FOR_MS: u64 = 1_800;
const STREAM_VALID_FOR_MS: u64 = 1_000;
const CAN_WAIT: Duration = Duration::from_millis(300);

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn joint_control_updates_both_ankles_until_the_streamed_target_expires() -> Result<()> {
    let mut fixture = AnkleFixture::spawn(22450, INITIAL_FEEDBACK, "periodic", 300, true, 2_000)?;
    let mut client = connect(&mut fixture.hardwared, &fixture.endpoint).await?;
    let group = scenario::inventory(&client)
        .await?
        .groups
        .into_iter()
        .find(|group| group.name == GROUP)
        .context("joint control group missing from inventory")?;
    assert_eq!(
        group
            .commandable_joints
            .iter()
            .map(String::as_str)
            .collect::<BTreeSet<_>>(),
        BTreeSet::from(JOINTS),
    );
    assert_eq!(group.commandable_joints.len(), JOINTS.len());

    let lease = scenario::acquire(&client, GROUP, "joint-control-e2e", 10_000).await?;
    assert_eq!(scenario::enable(&client, &lease).await?, GroupState::Damped);
    start_joints(&mut client, &lease, START_VALID_FOR_MS).await?;
    let observed = &mut fixture.observed_commands;
    expect_shaft_commands(observed, Some(START)).await?;
    reject_motor_stream(&mut client, &lease).await?;

    let (submit, commands) = mpsc::channel(1);
    let mut replies = client
        .stream_joint_references(ReceiverStream::new(commands))
        .await?
        .into_inner();
    let send = |sequence, valid_for_ms, commands| {
        submit.send(StreamJointReferencesRequest {
            group: GROUP.into(),
            lease_token: lease.token.clone(),
            sequence,
            valid_for_ms,
            commands,
            motor_gains: motor_gains(),
        })
    };
    let sent_at = Instant::now();
    send(2, STREAM_VALID_FOR_MS, joint_targets(STREAM_POSITION)).await?;
    scenario::require_accepted(&mut replies, 2).await?;
    let accepted_at = Instant::now();
    expect_shaft_commands(observed, Some(STREAM)).await?;

    // 13 Nm is within the joint effort limit and requires more than 6 Nm from each
    // left shaft at this pose. The fixture limits each shaft to 4 Nm.
    let excessive_effort = JOINTS
        .map(|joint_name| JointCommand {
            joint_name: joint_name.into(),
            torque_feedforward: if joint_name == JOINTS[0] { 13.0 } else { 0.0 },
            ..Default::default()
        })
        .into();
    send(3, 2_000, excessive_effort).await?;
    scenario::require_command_result(&mut replies, 3, CommandResult::Unsafe).await?;
    // A joint target cannot silently fall back to host PD or change a shaft's gains.
    submit
        .send(StreamJointReferencesRequest {
            group: GROUP.into(),
            lease_token: lease.token.clone(),
            sequence: 4,
            valid_for_ms: STREAM_VALID_FOR_MS,
            commands: joint_targets(START_POSITION),
            motor_gains: Vec::new(),
        })
        .await?;
    scenario::require_command_result(&mut replies, 4, CommandResult::IncompleteGroup).await?;
    expect_shaft_commands(observed, Some(STREAM)).await?;

    let validity = Duration::from_millis(STREAM_VALID_FOR_MS);
    sleep_until(sent_at + validity / 2).await;
    fixture.feedback.send(MOVED_FEEDBACK)?;
    expect_shaft_commands(observed, Some(MOVED)).await?;
    let expiry_observation = accepted_at + validity + CAN_WAIT;
    let expired = scenario::state_frame_when(
        &client,
        expiry_observation.saturating_duration_since(Instant::now()),
        |frame| (frame.groups[0].state() != GroupState::Running).then_some(frame),
    )
    .await
    .context("waiting for the streamed target's original deadline with feedback still active")?;
    assert!(Instant::now() >= sent_at + validity);
    assert_eq!(expired.groups[0].state(), GroupState::Damped);
    assert_eq!(expired.groups[0].cause(), GroupCause::CommandTimeout);
    expect_shaft_commands(observed, None).await?;

    fixture.feedback.send(INITIAL_FEEDBACK)?;
    scenario::state_frame_when(&client, CAN_WAIT, |frame| {
        MOTORS
            .into_iter()
            .zip(INITIAL_FEEDBACK.position)
            .all(|((name, _), position)| {
                frame.motors.iter().any(|motor| {
                    motor.motor_name == name
                        && motor.sample_monotonic_ns > expired.captured_monotonic_ns + 40_000_000
                        && (motor.position - position).abs() < 0.0004
                })
            })
            .then_some(())
    })
    .await
    .context("waiting for fresh feedback after joint command timeout")?;
    while let Ok(command) = observed.try_recv() {
        assert!(
            command.torque.abs() < 0.002,
            "effort resumed after expiration: {command:?}"
        );
    }

    drop(submit);
    drop(replies);
    start_joints(&mut client, &lease, START_VALID_FOR_MS).await?;
    expect_shaft_commands(observed, Some(START)).await?;
    fixture.feedback.send(FixtureFeedback {
        missing: Some(66),
        ..INITIAL_FEEDBACK
    })?;
    super::wait_for_fault(&client, GroupCause::StaleFeedback).await?;
    expect_shaft_commands(observed, None).await?;
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn on_update_joint_control_expires_and_faults_before_sending_excess_effort() -> Result<()> {
    // Shaft feedback during control arrives only in reply to CAN commands.
    let mut fixture = AnkleFixture::spawn(22460, INITIAL_FEEDBACK, "on_update", 1, false, 2_000)?;
    let mut client = connect(&mut fixture.hardwared, &fixture.endpoint).await?;
    let lease = scenario::acquire(&client, GROUP, "on-update-joint-control-e2e", 10_000).await?;
    assert_eq!(scenario::enable(&client, &lease).await?, GroupState::Damped);

    let valid_for_ms = 350;
    let validity = Duration::from_millis(valid_for_ms);
    let sent_at = Instant::now();
    start_joints(&mut client, &lease, valid_for_ms).await?;
    let accepted_at = Instant::now();
    let observed = &mut fixture.observed_commands;
    expect_shaft_commands(observed, Some(START)).await?;
    let deadline = accepted_at + validity + CAN_WAIT;
    let state = scenario::state_frame_when(
        &client,
        deadline.saturating_duration_since(Instant::now()),
        |frame| (frame.groups[0].state() != GroupState::Running).then_some(frame),
    )
    .await
    .context("waiting for the OnUpdate group's joint command deadline")?;
    assert!(Instant::now() >= sent_at + validity);
    assert_eq!(state.groups[0].state(), GroupState::Damped);
    assert_eq!(state.groups[0].cause(), GroupCause::CommandTimeout);
    expect_shaft_commands(observed, None).await?;

    start_joints(&mut client, &lease, START_VALID_FOR_MS).await?;
    let (submit, commands) = mpsc::channel(1);
    let mut replies = client
        .stream_joint_references(ReceiverStream::new(commands))
        .await?
        .into_inner();
    let mut targets = joint_targets(STREAM_POSITION);
    targets[0].torque_feedforward = 7.0;
    targets[1].torque_feedforward = -1.6;
    submit
        .send(StreamJointReferencesRequest {
            group: GROUP.into(),
            lease_token: lease.token.clone(),
            sequence: 2,
            valid_for_ms: STREAM_VALID_FOR_MS,
            commands: targets,
            motor_gains: motor_gains(),
        })
        .await?;
    scenario::require_accepted(&mut replies, 2).await?;
    let near_limit = ShaftTargets {
        torque: [3.93471, -2.90279, STREAM.torque[2], STREAM.torque[3]],
        ..STREAM
    };
    expect_shaft_commands(observed, Some(near_limit)).await?;
    // The new lever arm raises the held feedforward on shaft 1 above 4 N·m.
    fixture.feedback.send(MOVED_FEEDBACK)?;
    super::wait_for_fault(&client, GroupCause::CommandLimit).await?;
    expect_shaft_commands(observed, None).await?;
    let until = Instant::now() + Duration::from_millis(40);
    while let Ok(Some(command)) = timeout_at(until, observed.recv()).await {
        assert!(
            command.torque.abs() < 0.002,
            "effort resumed after the command limit fault: {command:?}"
        );
    }
    Ok(())
}

fn joint_targets(positions: [f64; 4]) -> Vec<JointCommand> {
    (0..JOINTS.len())
        .map(|i| JointCommand {
            joint_name: JOINTS[i].into(),
            position: positions[i],
            velocity: [0.15, -0.05, -0.11, 0.06][i],
            torque_feedforward: [1.1, -0.8, 1.4, 0.5][i],
        })
        .collect()
}

fn motor_gains() -> Vec<MotorGains> {
    MOTORS
        .iter()
        .enumerate()
        .rev()
        .map(|(i, (name, _))| MotorGains {
            motor_name: (*name).into(),
            kp: KP[i],
            kd: KD[i],
        })
        .collect()
}

async fn start_joints(
    client: &mut HardwareClient,
    lease: &AcquireLeaseResponse,
    valid_for_ms: u64,
) -> Result<()> {
    let state = client
        .start_joint_reference_control(StartJointReferenceControlRequest {
            group: GROUP.into(),
            lease_token: lease.token.clone(),
            valid_for_ms,
            commands: joint_targets(START_POSITION),
            motor_gains: motor_gains(),
        })
        .await?
        .into_inner()
        .state();
    assert_eq!(state, GroupState::Running);
    Ok(())
}

async fn reject_motor_stream(
    client: &mut HardwareClient,
    lease: &AcquireLeaseResponse,
) -> Result<()> {
    let (submit, commands) = mpsc::channel(1);
    let mut replies = client
        .stream_commands(ReceiverStream::new(commands))
        .await?
        .into_inner();
    submit
        .send(StreamCommandsRequest {
            group: GROUP.into(),
            lease_token: lease.token.clone(),
            sequence: 100,
            valid_for_ms: START_VALID_FOR_MS,
            commands: super::targets(MIXED),
        })
        .await?;
    scenario::require_command_result(&mut replies, 100, CommandResult::InvalidState).await
}

async fn expect_shaft_commands(
    observed: &mut mpsc::UnboundedReceiver<ControlCommand>,
    expected: Option<ShaftTargets>,
) -> Result<()> {
    let mut remaining = BTreeSet::from([0, 1, 2, 3]);
    timeout(CAN_WAIT, async {
        while !remaining.is_empty() {
            let command = observed.recv().await.context("CAN observation ended")?;
            assert!(
                command.torque.abs() <= 4.002,
                "shaft torque limit: {command:?}"
            );
            let i = MOTORS
                .iter()
                .position(|(_, id)| *id == command.motor_id)
                .unwrap();
            let matches = match expected {
                Some(target) => {
                    (command.position - target.position[i]).abs() < 0.001
                        && (command.velocity - target.velocity[i]).abs() < 0.002
                        && (command.torque - target.torque[i]).abs() < 0.008
                        && (command.kp - KP[i]).abs() < 0.01
                        && (command.kd - KD[i]).abs() < 0.001
                }
                None => command.kp == 0.0 && command.kd > 0.0 && command.torque.abs() < 0.002,
            };
            if matches {
                remaining.remove(&i);
            }
        }
        Ok::<_, anyhow::Error>(())
    })
    .await
    .with_context(|| format!("waiting for shaft commands {expected:?} on motors {remaining:?}"))?
}

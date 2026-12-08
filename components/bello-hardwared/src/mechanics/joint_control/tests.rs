use std::path::Path;

use bello_robot_description::RobotDescription;

use super::*;
use crate::config::MotorConfig;
use crate::hardware::robstride::{Feedback, MotorSpec};

const TRANSMISSIONS: &str = include_str!("../../../tests/fixtures/transmissions.urdf");
const ANKLES: &str =
    include_str!("../../../../bello-robot-description/tests/fixtures/bello_mini_ankles.urdf");

fn robot(xml: &str) -> RobotDescription {
    let file = tempfile::NamedTempFile::new().unwrap();
    std::fs::write(file.path(), xml).unwrap();
    RobotDescription::load(file.path()).unwrap()
}

fn motor_name(coordinate: &str) -> MotorName {
    MotorName::from(format!("motor_{coordinate}"))
}

fn envelope(description: &RobotDescription, coordinates: &[&str]) -> MechanicalEnvelope {
    let specs: HashMap<_, _> = coordinates
        .iter()
        .enumerate()
        .map(|(index, coordinate)| {
            let config: MotorConfig = serde_yaml::from_str(&format!(
                "name: {}\ncoordinate: {coordinate}\nbus: bus\nid: {}\nmodel: RS_02",
                motor_name(coordinate),
                index + 1,
            ))
            .unwrap();
            let spec = MotorSpec::try_from(&config).unwrap();
            (spec.name.clone(), spec)
        })
        .collect();
    let names: Vec<_> = coordinates.iter().copied().map(motor_name).collect();
    MechanicalEnvelope::build(description, &names, &specs, 0.1).unwrap()
}

fn feedback(position: f64, velocity: f64) -> Feedback {
    Feedback {
        position,
        velocity,
        ..Feedback::default()
    }
}

fn target(joint: &str, position: f64, velocity: f64, torque: f64) -> (String, JointCommand) {
    (
        joint.into(),
        JointCommand {
            joint: joint.into(),
            position,
            velocity,
            torque_feedforward: torque,
        },
    )
}

fn gains(motors: impl IntoIterator<Item = MotorName>) -> HashMap<MotorName, MotorGains> {
    motors
        .into_iter()
        .enumerate()
        .map(|(index, motor)| {
            let gains = MotorGains {
                motor: motor.clone(),
                kp: 10.0 + index as f64,
                kd: 0.5 + index as f64,
            };
            (motor, gains)
        })
        .collect()
}

fn assert_command(actual: ImpedanceCommand, reference: [f64; 3], gains: &MotorGains) {
    for (actual, expected) in [actual.position, actual.velocity, actual.torque]
        .into_iter()
        .zip(reference)
    {
        near(actual, expected);
    }
    assert_eq!((actual.kp, actual.kd), (gains.kp, gains.kd));
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-7, "{actual} != {expected}");
}

#[test]
fn capability_lists_joints_in_stable_order_only_for_the_whole_group() {
    let description = robot(TRANSMISSIONS);
    let coordinates = [
        "parallel_b",
        "diff_b",
        "direct_joint",
        "diff_a",
        "parallel_a",
    ];
    let expected = ["direct_joint", "pitch_joint", "roll_joint", "shared_joint"];
    assert_eq!(
        envelope(&description, &coordinates).commandable_joints(),
        expected
    );
    let mut reversed = coordinates;
    reversed.reverse();
    assert_eq!(
        envelope(&description, &reversed).commandable_joints(),
        expected
    );
    let unsupported = envelope(&description, &["direct_joint", "unmapped"]);
    assert!(unsupported.commandable_joints().is_empty());
    assert_eq!(
        unsupported.validate_joint_targets(&HashMap::new()),
        Err(CommandError::JointControlUnavailable)
    );
}

#[test]
fn direct_reference_preserves_requested_position_velocity_torque_and_motor_gains() {
    let envelope = envelope(&robot(TRANSMISSIONS), &["direct_joint"]);
    let motor = motor_name("direct_joint");
    let gains = gains([motor.clone()]);
    let targets = HashMap::from([target("direct_joint", 1.2, -0.8, 1.0)]);
    let JointMotorCommands {
        commands,
        ankle_feedforward,
    } = envelope.joint_motor_commands(&targets, &gains).unwrap();
    assert_command(commands[&motor], [1.2, -0.8, 1.0], &gains[&motor]);
    assert!(ankle_feedforward.is_empty());
}

#[test]
fn parallel_references_apply_signed_reductions_offsets_and_equal_torque_shares() {
    let description = robot(
        &TRANSMISSIONS
            .replacen(
                "<joint name=\"shared_joint\"/>",
                "<joint name=\"shared_joint\"><offset>0.1</offset></joint>",
                1,
            )
            .replace(
                "<joint name=\"shared_joint\"/>",
                "<joint name=\"shared_joint\"><offset>-0.15</offset></joint>",
            ),
    );
    let envelope = envelope(&description, &["parallel_a", "parallel_b"]);
    let first = motor_name("parallel_a");
    let second = motor_name("parallel_b");
    let gains = gains([second.clone(), first.clone()]);
    let mut samples = HashMap::from([
        (first.clone(), feedback(-0.1, -0.4)),
        (second.clone(), feedback(0.84, 1.8)),
    ]);
    let targets = HashMap::from([target("shared_joint", 0.6, 0.2, 4.0)]);
    let commands = envelope
        .joint_motor_commands(&targets, &gains)
        .unwrap()
        .commands;
    assert_command(commands[&first], [-0.5, -0.2, -2.0], &gains[&first]);
    assert_command(commands[&second], [1.5, 0.4, 1.0], &gains[&second]);

    envelope.validate_feedback_positions(&samples).unwrap();
    samples.get_mut(&second).unwrap().position += 0.4;
    assert!(envelope.validate_feedback_positions(&samples).is_err());
}

#[test]
fn differential_references_apply_signed_reductions_offsets_and_torque_mapping() {
    let description = robot(
        &TRANSMISSIONS
            .replace("<joint name=\"roll_joint\"/>", "<joint name=\"roll_joint\"><mechanicalReduction>0.5</mechanicalReduction><offset>0.1</offset></joint>")
            .replace("<joint name=\"pitch_joint\"/>", "<joint name=\"pitch_joint\"><mechanicalReduction>-3</mechanicalReduction><offset>-0.25</offset></joint>")
            .replace("<actuator name=\"diff_a\"/>", "<actuator name=\"diff_a\"><mechanicalReduction>-2</mechanicalReduction></actuator>")
            .replace("<actuator name=\"diff_b\"/>", "<actuator name=\"diff_b\"><mechanicalReduction>4</mechanicalReduction></actuator>"),
    );
    let envelope = envelope(&description, &["diff_a", "diff_b"]);
    let first = motor_name("diff_a");
    let second = motor_name("diff_b");
    let gains = gains([second.clone(), first.clone()]);
    let mut samples = HashMap::from([
        (first.clone(), feedback(0.8, -2.9)),
        (second.clone(), feedback(2.0, -3.8)),
    ]);
    let targets = HashMap::from([
        target("roll_joint", 0.18, 0.12, 2.0),
        target("pitch_joint", 0.25, 0.2, -1.0),
    ]);
    let commands = envelope
        .joint_motor_commands(&targets, &gains)
        .unwrap()
        .commands;
    assert_command(commands[&first], [2.92, 1.08, -13.0 / 12.0], &gains[&first]);
    assert_command(
        commands[&second],
        [6.16, 2.64, 11.0 / 24.0],
        &gains[&second],
    );

    envelope.validate_feedback_positions(&samples).unwrap();
    samples.get_mut(&second).unwrap().position += 2.0;
    assert!(envelope.validate_feedback_positions(&samples).is_err());
}

#[test]
fn dual_crank_velocity_follows_the_reference_trajectory_and_torque_follows_measured_pose() {
    let description = robot(ANKLES);
    for linkage in description.dual_cranks() {
        let coordinates = linkage.rods.each_ref().map(|rod| rod.coordinate.as_str());
        let envelope = envelope(&description, &coordinates);
        let motors = coordinates.map(motor_name);
        let gains = gains(motors.iter().rev().cloned());
        let [pitch, roll] = &linkage.joints;
        let pose = DualCrankPose {
            pitch: 0.4,
            roll: -0.1,
        };
        let targets = HashMap::from([
            target(pitch, pose.pitch, 0.2, 1.0),
            target(roll, pose.roll, -0.04, -1.5),
        ]);
        let JointMotorCommands {
            mut commands,
            ankle_feedforward,
        } = envelope.joint_motor_commands(&targets, &gains).unwrap();
        let shafts = motors.each_ref().map(|motor| commands[motor].position);
        let reconstructed = linkage.solve(shafts, None).unwrap().pose;
        near(reconstructed.pitch, pose.pitch);
        near(reconstructed.roll, pose.roll);
        let step = |dt| {
            linkage
                .motors(DualCrankPose {
                    pitch: pose.pitch + 0.2 * dt,
                    roll: pose.roll - 0.04 * dt,
                })
                .unwrap()
                .motors
        };
        let dt = 1e-5;
        let before = step(-dt);
        let after = step(dt);
        for (index, motor) in motors.iter().enumerate() {
            near(
                commands[motor].velocity,
                (after[index] - before[index]) / (2.0 * dt),
            );
            assert_eq!(
                (commands[motor].kp, commands[motor].kd),
                (gains[motor].kp, gains[motor].kd)
            );
        }
        let mut cache = DualCrankFeedbackState::default();
        assert_eq!(
            envelope.dual_crank_feedforward(&ankle_feedforward, &cache, |_, _| {}),
            Err(CommandError::StaleJointFeedback)
        );
        let mut previous_torque = None::<f64>;
        for measured in [
            DualCrankPose {
                pitch: 0.0,
                roll: 0.1,
            },
            DualCrankPose {
                pitch: 0.3,
                roll: -0.2,
            },
        ] {
            let measured = linkage.motors(measured).unwrap();
            let samples: HashMap<_, _> = motors
                .iter()
                .cloned()
                .zip(measured.motors.map(|position| feedback(position, 0.35)))
                .collect();
            let read = |motor: &MotorName| samples.get(motor).copied();
            envelope.track_feedback_positions(read, &mut cache).unwrap();
            envelope
                .dual_crank_feedforward(&ankle_feedforward, &cache, |motor, torque| {
                    commands.get_mut(motor).unwrap().torque = torque;
                })
                .unwrap();
            let torque = motors.each_ref().map(|motor| commands[motor].torque);
            let [pitch_effort, roll_effort] = measured.joint_torque(torque);
            near(pitch_effort, 1.0);
            near(roll_effort, -1.5);
            if let Some(previous_torque) = previous_torque {
                assert!((previous_torque - torque[0]).abs() > 0.01);
            }
            previous_torque = Some(torque[0]);
        }
    }
}

#[test]
fn dual_crank_accepts_a_reachable_equilibrium_beyond_joint_stops_and_rejects_unreachable_references()
 {
    let description = RobotDescription::load(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../descriptions/bello_mini/urdf/bello_mini.urdf"),
    )
    .unwrap();
    let linkage = &description.dual_cranks()[0];
    let coordinates = linkage.rods.each_ref().map(|rod| rod.coordinate.as_str());
    let envelope = envelope(&description, &coordinates);
    let motors = coordinates.map(motor_name);
    let gains = gains(motors.clone());
    let [pitch, roll] = &linkage.joints;
    let beyond_stop = 18_f64.to_radians();
    let pose = DualCrankPose {
        pitch: 0.0,
        roll: beyond_stop,
    };
    assert!(!linkage.contains_pose(pose));
    let targets = HashMap::from([
        target(pitch, 0.0, 0.0, 0.0),
        target(roll, beyond_stop, 0.0, 0.0),
    ]);
    let commands = envelope
        .joint_motor_commands(&targets, &gains)
        .unwrap()
        .commands;
    let wide = robot(ANKLES);
    let expected = wide.dual_cranks()[0].motors(pose).unwrap().motors;
    for (motor, position) in motors.iter().zip(expected) {
        assert_command(commands[motor], [position, 0.0, 0.0], &gains[motor]);
    }

    for (pitch_position, roll_position) in [
        (0.0, std::f64::consts::TAU),
        (30_f64.to_radians(), 0.5806553497051826),
    ] {
        let targets = HashMap::from([
            target(pitch, pitch_position, 0.0, 0.0),
            target(roll, roll_position, 0.0, 0.0),
        ]);
        assert!(matches!(
            envelope.joint_motor_commands(&targets, &gains),
            Err(CommandError::InvalidJointCommand(_))
        ));
    }

    assert!(
        envelope
            .track_feedback_positions(
                |_| Some(feedback(10.0, 0.0)),
                &mut DualCrankFeedbackState::default(),
            )
            .is_err()
    );
}

#[test]
fn rejects_unknown_incomplete_and_nonfinite_joint_targets() {
    let envelope = envelope(&robot(TRANSMISSIONS), &["direct_joint"]);
    let motor = motor_name("direct_joint");
    let gains = gains([motor]);

    assert!(matches!(
        envelope.joint_motor_commands(&HashMap::new(), &gains),
        Err(CommandError::IncompleteGroup)
    ));
    for targets in [
        HashMap::from([target("wrong", 0.0, 0.0, 0.0)]),
        HashMap::from([target("direct_joint", f64::NAN, 0.0, 0.0)]),
        HashMap::from([target("direct_joint", 0.0, f64::INFINITY, 0.0)]),
        HashMap::from([target("direct_joint", 0.0, 0.0, f64::NEG_INFINITY)]),
    ] {
        assert!(matches!(
            envelope.joint_motor_commands(&targets, &gains),
            Err(CommandError::InvalidJointCommand(_))
        ));
    }
}

use bello_robot_description::{DualCrankPose, RobotDescription};
use nalgebra::Vector2;

use super::*;
use crate::config::MotorConfig;
use crate::hardware::robstride::MotorSpec;

const TRANSMISSIONS: &str = include_str!("../../../tests/fixtures/transmissions.urdf");
const ANKLES: &str =
    include_str!("../../../../bello-robot-description/tests/fixtures/bello_mini_ankles.urdf");

fn robot(xml: &str) -> RobotDescription {
    let file = tempfile::NamedTempFile::new().unwrap();
    std::fs::write(file.path(), xml).unwrap();
    RobotDescription::load(file.path()).unwrap()
}

fn envelope(description: &RobotDescription, coordinates: &[&str]) -> MechanicalEnvelope {
    let specs: HashMap<_, _> = coordinates
        .iter()
        .enumerate()
        .map(|(index, coordinate)| {
            let config: MotorConfig = serde_yaml::from_str(&format!(
                "name: {coordinate}\ncoordinate: {coordinate}\nbus: bus\nid: {}\nmodel: RS_02",
                index + 1,
            ))
            .unwrap();
            let spec = MotorSpec::try_from(&config).unwrap();
            (spec.name.clone(), spec)
        })
        .collect();
    let names: Vec<_> = coordinates.iter().copied().map(MotorName::from).collect();
    MechanicalEnvelope::build(description, &names, &specs, 0.1).unwrap()
}

fn feedback(position: f64, velocity: f64) -> Feedback {
    Feedback {
        position,
        velocity,
        ..Feedback::default()
    }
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
fn direct_impedance_uses_an_unclamped_equilibrium_and_zero_wire_gains() {
    let envelope = envelope(&robot(TRANSMISSIONS), &["direct_joint"]);
    let motor = MotorName::from("direct_joint");
    let measured = feedback(0.5, 0.2);
    let mut targets = HashMap::from([(
        "direct_joint".into(),
        ImpedanceCommand {
            position: 2.0,
            velocity: -0.8,
            torque: 1.0,
            kp: 2.0,
            kd: 0.5,
        },
    )]);
    let mut cache = DualCrankFeedbackState::default();
    let commands = envelope
        .joint_efforts(&targets, |_| Some(measured), &mut cache)
        .unwrap();
    assert_eq!(
        commands[&motor],
        ImpedanceCommand {
            position: 0.5,
            torque: 3.5,
            ..ImpedanceCommand::default()
        },
    );

    *targets.get_mut("direct_joint").unwrap() = ImpedanceCommand {
        position: f64::MAX,
        velocity: -f64::MAX,
        torque: -2.5,
        ..ImpedanceCommand::default()
    };
    assert_eq!(
        envelope
            .joint_efforts(&targets, |_| Some(measured), &mut cache)
            .unwrap()[&motor]
            .torque,
        -2.5,
    );
}

#[test]
fn parallel_drives_share_joint_effort_and_reconstruct_shifted_feedback() {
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
    let first = MotorName::from("parallel_a");
    let second = MotorName::from("parallel_b");
    let samples = HashMap::from([
        (first.clone(), feedback(-0.1, -0.4)),
        (second.clone(), feedback(0.84, 1.8)),
    ]);
    let commands = envelope
        .joint_efforts(
            &HashMap::from([(
                "shared_joint".into(),
                ImpedanceCommand {
                    position: 0.6,
                    velocity: 0.2,
                    torque: 3.56,
                    kp: 10.0,
                    kd: 5.0,
                },
            )]),
            |motor| samples.get(motor).copied(),
            &mut DualCrankFeedbackState::default(),
        )
        .unwrap();
    near(commands[&first].torque, -2.0);
    near(commands[&second].torque, 1.0);
}

#[test]
fn differential_preserves_virtual_work_with_nonunit_signed_reductions() {
    let description = robot(
        &TRANSMISSIONS
            .replace("<joint name=\"roll_joint\"/>", "<joint name=\"roll_joint\"><mechanicalReduction>0.5</mechanicalReduction><offset>0.1</offset></joint>")
            .replace("<joint name=\"pitch_joint\"/>", "<joint name=\"pitch_joint\"><mechanicalReduction>-3</mechanicalReduction><offset>-0.25</offset></joint>")
            .replace("<actuator name=\"diff_a\"/>", "<actuator name=\"diff_a\"><mechanicalReduction>-2</mechanicalReduction></actuator>")
            .replace("<actuator name=\"diff_b\"/>", "<actuator name=\"diff_b\"><mechanicalReduction>4</mechanicalReduction></actuator>"),
    );
    let envelope = envelope(&description, &["diff_a", "diff_b"]);
    let first = MotorName::from("diff_a");
    let second = MotorName::from("diff_b");
    let samples = HashMap::from([
        (first.clone(), feedback(0.8, -2.9)),
        (second.clone(), feedback(2.0, -3.8)),
    ]);
    let targets = HashMap::from([
        (
            "roll_joint".into(),
            ImpedanceCommand {
                position: 0.5,
                velocity: 0.1,
                torque: 2.0,
                kp: 4.0,
                kd: 2.0,
            },
        ),
        (
            "pitch_joint".into(),
            ImpedanceCommand {
                position: 0.25,
                velocity: 0.2,
                torque: -1.0,
                kp: 6.0,
                kd: 3.0,
            },
        ),
    ]);
    let commands = envelope
        .joint_efforts(
            &targets,
            |motor| samples.get(motor).copied(),
            &mut DualCrankFeedbackState::default(),
        )
        .unwrap();
    let [(_, roll), (_, pitch)] = description.transmissions()[0]
        .resolve_torques(
            &[(&first, commands[&first]), (&second, commands[&second])]
                .into_iter()
                .map(|(name, command)| (name.to_string(), command.torque))
                .collect(),
        )
        .unwrap();
    near(roll, 2.4);
    near(pitch, 2.9);
}

#[test]
fn dual_crank_uses_the_jacobian_at_each_measured_pose() {
    let description = robot(ANKLES);
    let linkage = &description.dual_cranks()[0];
    let coordinates = linkage.rods.each_ref().map(|rod| rod.coordinate.as_str());
    let envelope = envelope(&description, &coordinates);
    let motors = coordinates.map(MotorName::from);
    let [pitch, roll] = &linkage.joints;
    let targets = HashMap::from([
        (
            pitch.clone(),
            ImpedanceCommand {
                position: 0.4,
                velocity: 0.2,
                torque: 1.0,
                kp: 3.0,
                kd: 2.0,
            },
        ),
        (
            roll.clone(),
            ImpedanceCommand {
                torque: -1.5,
                ..ImpedanceCommand::default()
            },
        ),
    ]);
    let mut cache = DualCrankFeedbackState::default();
    for (pitch, roll) in [(0.0, 0.1), (0.3, -0.2)] {
        let pose = DualCrankPose { pitch, roll };
        let measured = linkage.motors(pose).unwrap();
        let velocities: [f64; 2] = (measured.jacobian * Vector2::new(0.6, -0.3)).into();
        let samples = motors
            .iter()
            .cloned()
            .zip(measured.motors.into_iter().zip(velocities))
            .map(|(motor, (position, velocity))| (motor, feedback(position, velocity)))
            .collect::<HashMap<_, _>>();
        let read = |motor: &MotorName| samples.get(motor).copied();
        envelope.track_feedback_positions(read, &mut cache).unwrap();
        let commands = envelope.joint_efforts(&targets, read, &mut cache).unwrap();
        let [pitch_effort, roll_effort] =
            measured.joint_torque(motors.each_ref().map(|motor| commands[motor].torque));
        near(pitch_effort, 1.4 - 3.0 * pitch);
        near(roll_effort, -1.5);
    }
    assert!(matches!(
        envelope.joint_efforts(&targets, |_| Some(feedback(10.0, 0.0)), &mut cache),
        Err(CommandError::InvalidJointFeedback(_))
    ));
    let toggle_motors = [0.09903740758730706, 1.8835690584202416];
    let samples = HashMap::from([
        (motors[0].clone(), feedback(toggle_motors[0], 0.0)),
        (motors[1].clone(), feedback(toggle_motors[1], 0.0)),
    ]);
    assert!(matches!(
        envelope.joint_efforts(
            &targets,
            |motor| samples.get(motor).copied(),
            &mut DualCrankFeedbackState::default(),
        ),
        Err(CommandError::InvalidJointFeedback(_))
    ));
}

#[test]
fn rejects_unknown_incomplete_nonfinite_and_unavailable_inputs() {
    let envelope = envelope(&robot(TRANSMISSIONS), &["direct_joint"]);
    let mut cache = DualCrankFeedbackState::default();
    assert_eq!(
        envelope.validate_joint_targets(&HashMap::new()),
        Err(CommandError::IncompleteGroup)
    );
    assert!(matches!(
        envelope.validate_joint_targets(&HashMap::from([(
            "wrong".into(),
            ImpedanceCommand::default()
        )])),
        Err(CommandError::InvalidJointCommand(_))
    ));
    let targets = HashMap::from([("direct_joint".into(), ImpedanceCommand::default())]);
    assert_eq!(
        envelope.joint_efforts(&targets, |_| None, &mut cache),
        Err(CommandError::StaleJointFeedback)
    );
    assert!(matches!(
        envelope.joint_efforts(&targets, |_| Some(feedback(0.0, f64::NAN)), &mut cache),
        Err(CommandError::InvalidJointFeedback(_))
    ));
    for (kp, position) in [(f64::NAN, 0.0), (-1.0, 0.0), (2.0, f64::MAX)] {
        let targets = HashMap::from([(
            "direct_joint".into(),
            ImpedanceCommand {
                position,
                kp,
                ..ImpedanceCommand::default()
            },
        )]);
        assert!(matches!(
            envelope.joint_efforts(&targets, |_| Some(Feedback::default()), &mut cache),
            Err(CommandError::InvalidJointCommand(_))
        ));
    }
}

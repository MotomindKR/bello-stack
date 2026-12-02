use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use bello_robot_description::{AnkleError, AnklePose, RobotDescription};
use nalgebra::{Point3, Vector2};

const URDF: &str = include_str!("fixtures/bello_mini_ankles.urdf");
const CAD_POSES: &str = include_str!("fixtures/ankle_cad_poses.csv");

fn fixture() -> RobotDescription {
    RobotDescription::load(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/bello_mini_ankles.urdf"),
    )
    .unwrap()
}

fn parse(xml: &str) -> anyhow::Result<RobotDescription> {
    let file = tempfile::NamedTempFile::new().unwrap();
    std::fs::write(file.path(), xml).unwrap();
    RobotDescription::load(file.path())
}

fn pose(pitch_deg: f64, roll_deg: f64) -> AnklePose {
    AnklePose {
        pitch: pitch_deg.to_radians(),
        roll: roll_deg.to_radians(),
    }
}

#[test]
fn cad_sweep_matches_both_directions_and_urdf_pin_positions() {
    let robot = fixture();
    assert_eq!(robot.ankles().len(), 2);
    for ankle in robot.ankles() {
        let pitch = robot.joint(&ankle.joints[0]).unwrap();
        let roll = robot.joint(&ankle.joints[1]).unwrap();
        let mut previous = None;
        for line in CAD_POSES.lines().skip(2) {
            let row: Vec<_> = line.split(',').collect();
            let q = pose(row[0].parse().unwrap(), row[1].parse().unwrap());
            let actual = ankle.motors(q);
            if row[2].is_empty() {
                assert_eq!(actual.unwrap_err(), AnkleError::Unreachable, "{line}");
                previous = None;
                continue;
            }
            let expected_motors: [f64; 2] = [row[2].parse().unwrap(), row[3].parse().unwrap()];
            let actual = actual.unwrap_or_else(|err| panic!("{line}: {err}"));
            for (expected, motor) in expected_motors.into_iter().zip(actual.motors) {
                assert!((expected - motor).abs() < 2e-8, "{line}: {motor}");
            }
            for seed in [None, previous] {
                let reconstructed = ankle
                    .solve(expected_motors, seed)
                    .unwrap_or_else(|err| panic!("{line}: {err}"));
                assert!((reconstructed.pose.pitch - q.pitch).abs() < 2e-8, "{line}");
                assert!((reconstructed.pose.roll - q.roll).abs() < 2e-8, "{line}");
            }
            previous = Some(q);
            let shin_from_foot = robot
                .link_transform(
                    &pitch.parent,
                    &roll.child,
                    &BTreeMap::from([(pitch.name.clone(), q.pitch), (roll.name.clone(), q.roll)]),
                )
                .unwrap();
            for (rod, motor) in ankle.rods.iter().zip(expected_motors) {
                assert!(
                    (rod.limits.lower..=rod.limits.upper).contains(&motor),
                    "{line}"
                );
                let foot = shin_from_foot * Point3::from(rod.foot_pin);
                let pin = pitch.origin * Point3::from(rod.crank_at(motor));
                assert!(((foot - pin).norm() - rod.length).abs() < 2e-12, "{line}");
            }
        }
    }
}

#[test]
fn velocity_and_virtual_work_agree_with_the_motor_motion() {
    let robot = fixture();
    for ankle in robot.ankles() {
        for q in [pose(0., 20.), pose(20., 15.), pose(-18., -12.)] {
            let q_dot = Vector2::new(0.7, -0.4);
            let motor_torque = Vector2::new(2.9, -1.3);
            let eps = 1e-6;
            let step = |h| {
                let q = AnklePose {
                    pitch: q.pitch + h * q_dot.x,
                    roll: q.roll + h * q_dot.y,
                };
                Vector2::from(ankle.motors(q).unwrap().motors)
            };
            let motor_velocity = (step(eps) - step(-eps)) / (2.0 * eps);
            let solution = ankle.motors(q).unwrap();
            assert!((solution.jacobian * q_dot - motor_velocity).amax() < 2e-9);
            assert!(
                (Vector2::from(solution.joint_velocity(motor_velocity.into())) - q_dot).amax()
                    < 2e-9
            );
            let joint_torque = Vector2::from(solution.joint_torque(motor_torque.into()));
            assert!((joint_torque.dot(&q_dot) - motor_torque.dot(&motor_velocity)).abs() < 1e-8);
        }
    }
}

#[test]
fn ankle_motor_ownership_and_invalid_measurements() {
    let robot = fixture();
    assert_eq!(
        robot.motor_coordinates(),
        BTreeSet::from([
            "left_ankle_motor_1",
            "left_ankle_motor_2",
            "right_ankle_motor_1",
            "right_ankle_motor_2",
        ])
    );
    for ankle in robot.ankles() {
        for rod in &ankle.rods {
            let coord = &rod.coordinate;
            assert_eq!(robot.ankle_for_coordinate(coord).unwrap().name, ankle.name);
            assert_eq!(robot.coordinate_velocity_limit(coord), Some(44.));
            assert_eq!(robot.coordinate_effort_limit(coord), Some(17.));
            assert_eq!(
                robot.coordinate_position_limits(coord),
                Some((rod.limits.lower, rod.limits.upper))
            );
            assert!(robot.coordinate_mapping(coord).is_none());
        }
        for joint in &ankle.joints {
            assert!(robot.is_passive_joint(joint));
            assert!(robot.coordinate_mapping(joint).is_none());
        }
        assert_eq!(
            ankle.motors(pose(f64::NAN, 0.)).unwrap_err(),
            AnkleError::NonFinite
        );
        assert_eq!(
            ankle.solve([0., f64::INFINITY], None).unwrap_err(),
            AnkleError::NonFinite
        );
        for q in [
            pose(-45., -35.),
            pose(-45., 35.),
            pose(45., -35.),
            pose(45., 35.),
        ] {
            assert!(ankle.contains_pose(q));
            assert_eq!(ankle.motors(q).unwrap_err(), AnkleError::Unreachable);
        }
        assert_eq!(
            ankle.solve([1.5, 1.5], None).unwrap_err(),
            AnkleError::Unreachable
        );
        assert_eq!(
            ankle.solve([0., std::f64::consts::TAU], None).unwrap_err(),
            AnkleError::Unreachable
        );
        let after_drop = ankle
            .solve([0., 0.], Some(pose(f64::NAN, f64::NAN)))
            .unwrap();
        assert!(after_drop.pose.pitch.abs() < 1e-8 && after_drop.pose.roll.abs() < 1e-8);
    }
}

#[test]
fn xml_rejects_invalid_geometry_and_accepts_signed_encoder_offsets() {
    for (from, to) in [
        ("shaft_axis=\"0 -1 0\"", "shaft_axis=\"0 0 0\""),
        ("branch=\"minus\"", "branch=\"plus\""),
        ("length=\"0.181999604896\"", "length=\"0.15\""),
        (
            "coordinate=\"left_ankle_motor_1\"",
            "coordinate=\"left_ankle_motor_2\"",
        ),
        (
            "pitch=\"left_ankle_pitch_joint\"",
            "pitch=\"right_ankle_pitch_joint\"",
        ),
        (
            "tensor=\"0.00034759747622491",
            "tensor=\"-0.00034759747622491",
        ),
    ] {
        assert!(parse(&URDF.replacen(from, to, 1)).is_err(), "{to}");
    }
    let reversed = parse(&URDF.replacen(
        "direction=\"1\" neutral=\"0\"",
        "direction=\"-1\" neutral=\"0.1\"",
        1,
    ))
    .unwrap();
    let nominal = fixture();
    let q = pose(20., 15.);
    let motor = nominal.ankles()[0].motors(q).unwrap().motors;
    let solution = reversed.ankles()[0].motors(q).unwrap();
    assert!((solution.motors[0] - (0.1 - motor[0])).abs() < 1e-12);
    assert!((solution.motors[1] - motor[1]).abs() < 1e-12);
    let reconstructed = reversed.ankles()[0].solve(solution.motors, None).unwrap();
    assert!((reconstructed.pose.pitch - q.pitch).abs() < 1e-8);
    assert!((reconstructed.pose.roll - q.roll).abs() < 1e-8);
}

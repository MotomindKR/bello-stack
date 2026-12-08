use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use bello_robot_description::{DualCrankError, DualCrankPose, RobotDescription};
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

#[test]
fn dual_crank_names_are_independent_of_the_robot_part() {
    let wrist = URDF
        .replace("left_ankle", "left_wrist")
        .replace("right_ankle", "right_wrist");
    let legacy = wrist
        .replace("bello:dual_crank", "bello:ankle")
        .replace("output_pin=", "foot_pin=")
        .replace("output_housing_inertia", "foot_housing_inertia")
        .replace("base_inertia", "shin_inertia");
    for xml in [wrist, legacy] {
        let robot = parse(&xml).unwrap();
        let crank = robot
            .dual_crank_for_coordinate("left_wrist_motor_1")
            .unwrap();
        let pose = pose(12.0, -5.0);
        let motors = crank.motors(pose).unwrap().motors;
        let solved = crank.solve(motors, None).unwrap().pose;
        assert!((solved.pitch - pose.pitch).abs() < 1e-7);
        assert!((solved.roll - pose.roll).abs() < 1e-7);
    }
}

fn pose(pitch_deg: f64, roll_deg: f64) -> DualCrankPose {
    DualCrankPose {
        pitch: pitch_deg.to_radians(),
        roll: roll_deg.to_radians(),
    }
}

#[test]
fn cad_sweep_matches_both_directions_and_urdf_pin_positions() {
    let robot = fixture();
    assert_eq!(robot.dual_cranks().len(), 2);
    for ankle in robot.dual_cranks() {
        let pitch = robot.joint(&ankle.joints[0]).unwrap();
        let roll = robot.joint(&ankle.joints[1]).unwrap();
        let mut previous = None;
        for line in CAD_POSES.lines().skip(2) {
            let row: Vec<_> = line.split(',').collect();
            let q = pose(row[0].parse().unwrap(), row[1].parse().unwrap());
            let actual = ankle.motors(q);
            if row[2].is_empty() {
                assert_eq!(actual.unwrap_err(), DualCrankError::Unreachable, "{line}");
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
                let foot = shin_from_foot * Point3::from(rod.output_pin);
                let pin = pitch.origin * Point3::from(rod.crank_at(motor));
                assert!(((foot - pin).norm() - rod.length).abs() < 2e-12, "{line}");
            }
        }
    }
}

#[test]
fn velocity_and_virtual_work_agree_with_the_motor_motion() {
    let robot = fixture();
    for ankle in robot.dual_cranks() {
        for q in [pose(0., 20.), pose(20., 15.), pose(-18., -12.)] {
            let q_dot = Vector2::new(0.7, -0.4);
            let motor_torque = Vector2::new(2.9, -1.3);
            let eps = 1e-6;
            let step = |h| {
                let q = DualCrankPose {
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
fn crank_toggle_returns_a_singular_error_in_both_directions() {
    let robot = fixture();
    let ankle = &robot.dual_cranks()[0];
    // At +30° pitch the lower crank circle is tangent to the rod-length sphere.
    let toggle = DualCrankPose {
        pitch: 30_f64.to_radians(),
        roll: 0.5806553497051826,
    };
    let motors = [0.09903740758730706, 1.8835690584202416];
    assert_eq!(ankle.motors(toggle).unwrap_err(), DualCrankError::Singular);
    assert_eq!(
        ankle.solve(motors, None).unwrap_err(),
        DualCrankError::Singular
    );
}

#[test]
fn previous_pose_cannot_select_between_competing_closures() {
    // These wider limits admit multiple foot poses with the same crank assembly.
    let robot = parse(
        &URDF
            .replace(
                "lower=\"-0.78539816339744828\" upper=\"0.78539816339744828\"",
                "lower=\"-3.13\" upper=\"3.13\"",
            )
            .replace(
                "lower=\"-0.6108652381980153\" upper=\"0.6108652381980153\"",
                "lower=\"-3.13\" upper=\"3.13\"",
            ),
    )
    .unwrap();
    let ankle = &robot.dual_cranks()[0];
    let near = pose(-175., 0.);
    let motors = ankle.motors(near).unwrap().motors;
    for seed in [None, Some(near)] {
        assert_eq!(
            ankle.solve(motors, seed).unwrap_err(),
            DualCrankError::Ambiguous
        );
    }
}

#[test]
fn feedback_can_reconstruct_just_beyond_the_command_workspace() {
    let robot = fixture();
    let ankle = &robot.dual_cranks()[0];
    let boundary = pose(45., 0.);
    let expected = ankle.motors(boundary).unwrap().motors;
    assert!(ankle.contains_pose(ankle.solve(expected, None).unwrap().pose));

    let extended = parse(&URDF.replace("upper=\"0.78539816339744828\"", "upper=\"0.79\"")).unwrap();
    let beyond = pose(45.1, 0.);
    let motors = extended.dual_cranks()[0].motors(beyond).unwrap().motors;
    let reconstructed = ankle.solve(motors, None).unwrap();
    assert!((reconstructed.pose.pitch - beyond.pitch).abs() < 1e-8);
    assert!(!ankle.contains_pose(reconstructed.pose));
    assert_eq!(
        ankle.motors(beyond).unwrap_err(),
        DualCrankError::Unreachable
    );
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
    for ankle in robot.dual_cranks() {
        for rod in &ankle.rods {
            let coord = &rod.coordinate;
            assert_eq!(
                robot.dual_crank_for_coordinate(coord).unwrap().name,
                ankle.name
            );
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
            DualCrankError::NonFinite
        );
        assert_eq!(
            ankle.solve([0., f64::INFINITY], None).unwrap_err(),
            DualCrankError::NonFinite
        );
        for q in [
            pose(-45., -35.),
            pose(-45., 35.),
            pose(45., -35.),
            pose(45., 35.),
        ] {
            assert!(ankle.contains_pose(q));
            assert_eq!(ankle.motors(q).unwrap_err(), DualCrankError::Unreachable);
        }
        assert_eq!(
            ankle.solve([1.5, 1.5], None).unwrap_err(),
            DualCrankError::Unreachable
        );
        assert_eq!(
            ankle.solve([0., std::f64::consts::TAU], None).unwrap_err(),
            DualCrankError::Unreachable
        );
        let after_drop = ankle
            .solve([0., 0.], Some(pose(f64::NAN, f64::NAN)))
            .unwrap();
        assert!(after_drop.pose.pitch.abs() < 1e-8 && after_drop.pose.roll.abs() < 1e-8);
    }
}

#[test]
fn pose_within_joint_limits_can_exceed_a_crank_stop() {
    let xml = URDF.replacen(r#"lower="-2" upper="2""#, r#"lower="-0.1" upper="0.1""#, 1);
    let robot = parse(&xml).unwrap();
    let linkage = &robot.dual_cranks()[0];
    let target = pose(0., 20.);
    assert!(linkage.contains_pose(target));
    assert_eq!(
        linkage.motors(target).unwrap_err(),
        DualCrankError::Unreachable
    );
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
        ("tensor=\"0.00034759747622491", "tensor=\"0.0007"),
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
    let motor = nominal.dual_cranks()[0].motors(q).unwrap().motors;
    let solution = reversed.dual_cranks()[0].motors(q).unwrap();
    assert!((solution.motors[0] - (0.1 - motor[0])).abs() < 1e-12);
    assert!((solution.motors[1] - motor[1]).abs() < 1e-12);
    let reconstructed = reversed.dual_cranks()[0]
        .solve(solution.motors, None)
        .unwrap();
    assert!((reconstructed.pose.pitch - q.pitch).abs() < 1e-8);
    assert!((reconstructed.pose.roll - q.roll).abs() < 1e-8);
}

#[test]
#[ignore = "run in release mode on the control CPU"]
fn ankle_solve_timing() {
    use std::hint::black_box;
    use std::time::Instant;

    let robot = fixture();
    let ankle = &robot.dual_cranks()[0];
    let samples: Vec<_> = (0..3000)
        .map(|tick| {
            let t = f64::from(tick) / 300.0;
            let q = pose(15.0 * (4.4 * t).sin(), 10.0 * (3.1 * t).sin());
            (q, ankle.motors(q).unwrap().motors)
        })
        .collect();
    let invalid = [[1.5, 1.5], [1.9, -1.9], [-1.9, 1.9], [-1.9, -1.9]];
    for motors in invalid {
        assert_eq!(
            ankle.solve(motors, None).unwrap_err(),
            DualCrankError::Unreachable
        );
    }
    for trial in 1..=5 {
        for mode in ["cold", "warm", "failed"] {
            let mut previous = None;
            let mut elapsed = Vec::with_capacity(samples.len());
            for (tick, &(expected, motors)) in samples.iter().enumerate() {
                let input = if mode == "failed" {
                    invalid[tick % invalid.len()]
                } else {
                    motors
                };
                let start = Instant::now();
                let result = black_box(ankle.solve(black_box(input), black_box(previous)));
                elapsed.push(start.elapsed().as_nanos());
                if mode == "failed" {
                    assert_eq!(result.unwrap_err(), DualCrankError::Unreachable);
                } else {
                    let actual = result.unwrap().pose;
                    assert!((actual.pitch - expected.pitch).abs() < 2e-8);
                    assert!((actual.roll - expected.roll).abs() < 2e-8);
                    previous = (mode == "warm").then_some(actual);
                }
            }
            elapsed.sort_unstable();
            println!(
                "{mode} trial {trial} ({} samples), p50 {} ns, p99 {} ns, max {} ns",
                elapsed.len(),
                elapsed[elapsed.len() / 2],
                elapsed[elapsed.len() * 99 / 100],
                elapsed.last().unwrap()
            );
        }
    }
}

#[test]
fn mini_stop_box_and_overtravel_use_the_same_assembly_branch() {
    let mini = RobotDescription::load(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../descriptions/bello_mini/urdf/bello_mini.urdf"),
    )
    .unwrap();
    let cad = fixture();
    let pitch_range = [-45_f64.to_radians(), 45_f64.to_radians()];
    let roll_range = [-35_f64.to_radians(), 35_f64.to_radians()];
    for ankle in mini.dual_cranks() {
        for pitch in (-40..=40).step_by(5) {
            for roll in (-15..=15).step_by(5) {
                let q = pose(f64::from(pitch), f64::from(roll));
                let shafts = ankle.motors(q).unwrap().motors;
                let out = ankle.solve_target(shafts, pitch_range, roll_range).unwrap();
                assert!(
                    (out.pose.pitch - q.pitch)
                        .abs()
                        .max((out.pose.roll - q.roll).abs())
                        < 1e-7
                );
            }
        }
        for (p, r) in [
            (0., 20.),
            (0., -20.),
            (45., 0.),
            (-45., 0.),
            (42., 16.),
            (-42., -16.),
        ] {
            let q = pose(p, r);
            let shafts = cad.dual_cranks()[0].motors(q).unwrap().motors;
            assert!(ankle.motors(q).is_err());
            assert!(ankle.solve(shafts, None).is_err());
            let recovered = ankle
                .solve_target(shafts, pitch_range, roll_range)
                .unwrap_or_else(|e| panic!("{p} {r}: {e}"));
            assert!(
                (recovered.pose.pitch - q.pitch)
                    .abs()
                    .max((recovered.pose.roll - q.roll).abs())
                    < 1e-7
            );
        }
    }
}

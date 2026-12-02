use std::path::Path;

use bello_robot_description::DualCrankPose;
use robstride_protocol::ControlCommand;

use super::*;
use crate::{
    Simulation,
    model::{ModelConfig, build},
};

fn config(name: &str) -> ModelConfig {
    ModelConfig::load(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("config")
            .join(name),
    )
    .unwrap()
}

fn description(config: &ModelConfig, hardware: &crate::model::Hardware) -> RobotDescription {
    RobotDescription::load(
        &config
            .hardware
            .parent()
            .unwrap()
            .join(&hardware.robot_description),
    )
    .unwrap()
}

fn set_pose(simulation: &mut Simulation, positions: &BTreeMap<String, f64>) {
    for (name, value) in positions {
        if let Some(id) = simulation
            .data
            .model()
            .name_to_id(MjtObj::mjOBJ_JOINT, name)
        {
            let address = simulation.data.model().jnt_qposadr()[id] as usize;
            simulation.data.qpos_mut()[address] = *value;
        }
    }
    simulation.forward();
}

fn joint_position(simulation: &Simulation, name: &str) -> f64 {
    let id = simulation.id(MjtObj::mjOBJ_JOINT, name).unwrap() as usize;
    simulation.data.qpos()[simulation.data.model().jnt_qposadr()[id] as usize]
}

#[test]
fn mini_ankle_modes_preserve_home_and_neutral_leg_mass_and_com() {
    let directory = tempfile::tempdir().unwrap();
    let mut config = config("bello_mini_ankles_comparison.yaml");
    let mut neutral_reference = None;
    for mode in [RodModel::ExplicitRods, RodModel::PinToPin] {
        config.physics.linkages.dual_cranks = mode;
        let path = directory.path().join(format!("{mode:?}.xml"));
        let mut model = build(&config, Some(&path)).unwrap();
        let description = description(&config, &model.hardware);
        let mut loaded = Simulation::load(&path).unwrap();
        assert_eq!(model.simulation.model().neq, 4);
        assert_eq!(
            model.simulation.model().nq,
            match mode {
                RodModel::ExplicitRods => 24,
                RodModel::PinToPin => 8,
            }
        );
        model.simulation.step();
        model.simulation.reset_home().unwrap();
        loaded.reset_home().unwrap();
        assert!(
            model
                .simulation
                .data
                .qpos()
                .iter()
                .zip(loaded.data.qpos())
                .all(|(a, b)| (a - b).abs() < 1e-14)
        );
        let mut neutral = BTreeMap::new();
        for ankle in description.dual_cranks() {
            let pose = DualCrankPose {
                pitch: -0.3,
                roll: 0.,
            };
            assert_eq!(joint_position(&loaded, &ankle.joints[0]), pose.pitch);
            assert_eq!(joint_position(&loaded, &ankle.joints[1]), pose.roll);
            let expected = ankle.motors(pose).unwrap().motors;
            for (side, rod) in ankle.rods.iter().enumerate() {
                let drive = model.coordinates[&rod.coordinate].actuator;
                assert!((loaded.actuator_state(drive).unwrap().0 - expected[side]).abs() < 1e-12);
                let joint = loaded.id(MjtObj::mjOBJ_JOINT, &rod.coordinate).unwrap() as usize;
                let compiled = loaded.data.model();
                assert_eq!(
                    compiled.dof_armature()[compiled.jnt_dofadr()[joint] as usize],
                    0.02
                );
                neutral.insert(rod.coordinate.clone(), rod.neutral);
                let ball = format!("{}_rod_{side}_ball", ankle.name);
                if let Some(id) = compiled.name_to_id(MjtObj::mjOBJ_JOINT, &ball) {
                    let address = compiled.jnt_qposadr()[id] as usize;
                    loaded.data.qpos_mut()[address..address + 4].copy_from_slice(&[1., 0., 0., 0.]);
                }
            }
            neutral.extend(ankle.joints.iter().map(|joint| (joint.clone(), 0.)));
        }
        set_pose(&mut loaded, &neutral);
        let statistics = |data: &MjData<_>| {
            ["left_knee_link", "right_knee_link"].map(|body| {
                let compiled = data.model();
                let id = compiled.name_to_id(MjtObj::mjOBJ_BODY, body).unwrap();
                (
                    compiled.body_subtreemass()[id],
                    Vector3::from(data.subtree_com()[id]),
                )
            })
        };
        if neutral_reference.is_none() {
            let source = config
                .hardware
                .parent()
                .unwrap()
                .join(&model.hardware.robot_description);
            let (mut spec, _assets) = crate::model_visual::imported_spec(&source, false).unwrap();
            spec.compiler_mut().set_fusestatic(false);
            let mut original = Simulation::from_model(spec.compile().unwrap()).unwrap();
            original.forward();
            neutral_reference = Some(statistics(&original.data));
        }
        for ((mass, com), (expected_mass, expected_com)) in statistics(&loaded.data)
            .into_iter()
            .zip(neutral_reference.unwrap())
        {
            assert!((mass - expected_mass).abs() < 1e-12);
            assert!((com - expected_com).norm() < 1e-12);
        }
    }
}

#[test]
fn milly_reduced_grippers_close_at_nonzero_home_and_sweep_without_rod_joints() {
    let directory = tempfile::tempdir().unwrap();
    for profile in [
        "milly.yaml",
        "milly_7dof_gimbal.yaml",
        "bello_mini_torso.yaml",
    ] {
        let mut config = config(profile);
        let full = build(&config, None).unwrap();
        let description = description(&config, &full.hardware);
        config.physics.linkages.grippers = RodModel::PinToPin;
        for linkage in description.slider_cranks() {
            config
                .initial_joint_positions
                .insert(linkage.driver.clone(), -1.4);
            let drive = config
                .physics
                .joint_dynamics
                .entry(linkage.driver.clone())
                .or_insert(crate::model_physics::JointDynamics {
                    damping: 0.002,
                    armature: 0.02,
                    limit_margin: 0.02,
                    limit_time_constant: Some(0.004),
                });
            drive.armature = 0.02;
        }
        let path = directory.path().join("gripper.xml");
        let reduced = build(&config, Some(&path)).unwrap();
        let mut simulation = Simulation::load(&path).unwrap();
        simulation.reset_home().unwrap();
        assert_eq!(full.coordinates.len(), reduced.coordinates.len());
        assert_eq!(
            full.simulation.model().nv - simulation.model().nv,
            2 * description.slider_cranks().len() as i64
        );
        let mass = |sim: &Simulation| sim.data.model().body_mass().iter().sum::<f64>();
        assert!((mass(&full.simulation) - mass(&simulation)).abs() < 1e-12);
        for linkage in description.slider_cranks() {
            let drive = reduced.coordinates[&linkage.driver].actuator;
            assert!((simulation.actuator_state(drive).unwrap().0 + 1.4).abs() < 1e-12);
            for step in 0..=100 {
                let mut initial = config.initial_joint_positions.clone();
                initial.insert(linkage.driver.clone(), -2.2 + 2.2 * f64::from(step) / 100.);
                set_pose(
                    &mut simulation,
                    &description.resolve_passive_positions(&initial).unwrap(),
                );
                for mechanism in description.slider_cranks() {
                    for side in 0..2 {
                        let pin = |role| {
                            site_position(
                                &simulation.data,
                                &format!("{}_{role}_{side}", mechanism.name),
                            )
                            .unwrap()
                        };
                        assert!(
                            ((pin("crank") - pin("slider")).norm() - mechanism.rod_length).abs()
                                < 1e-9
                        );
                    }
                }
                assert!(simulation.data.efc_pos().iter().all(|r| r.abs() < 1e-8));
            }
            simulation.reset_home().unwrap();
        }
    }
}

#[test]
fn mini_ankle_fixed_shin_tracks_mixed_targets_at_three_timesteps() {
    let mut config = config("bello_mini_ankles_comparison.yaml");
    for dt in [0.0025_f64, 0.001, 0.0005] {
        config.timestep_seconds = dt;
        let mut runs = Vec::new();
        for mode in [RodModel::ExplicitRods, RodModel::PinToPin] {
            config.physics.linkages.dual_cranks = mode;
            let mut model = build(&config, None).unwrap();
            let description = description(&config, &model.hardware);
            let mut trace = Vec::new();
            let mut max_length_error = 0.0_f64;
            let mut max_angle_error = 0.0_f64;
            let steps = (1. / dt).round() as i32;
            for step in 0..steps {
                let phase = std::f64::consts::TAU * f64::from(step) * dt;
                let pose = DualCrankPose {
                    pitch: -0.3 + 0.15 * phase.sin(),
                    roll: 0.10 * (1. - phase.cos()),
                };
                for ankle in description.dual_cranks() {
                    let desired = ankle.motors(pose).unwrap().motors;
                    for (side, rod) in ankle.rods.iter().enumerate() {
                        let drive = model.coordinates[&rod.coordinate].actuator;
                        model
                            .simulation
                            .set_impedance(
                                drive,
                                ControlCommand {
                                    motor_id: 0,
                                    position: desired[side],
                                    velocity: 0.,
                                    kp: 35.,
                                    kd: 1.,
                                    torque: 0.,
                                },
                                17.,
                            )
                            .unwrap();
                    }
                }
                model.simulation.step();
                model.simulation.forward();
                let mut sample = Vec::new();
                for ankle in description.dual_cranks() {
                    for (axis, expected) in [pose.pitch, pose.roll].into_iter().enumerate() {
                        let position = joint_position(&model.simulation, &ankle.joints[axis]);
                        max_angle_error = max_angle_error.max((position - expected).abs());
                        sample.push(position);
                    }
                    for (side, rod) in ankle.rods.iter().enumerate() {
                        let pin = |kind| {
                            site_position(
                                &model.simulation.data,
                                &format!("{}_{kind}_{side}", ankle.name),
                            )
                            .unwrap()
                        };
                        max_length_error = max_length_error
                            .max(((pin("crank") - pin("foot")).norm() - rod.length).abs());
                        let drive = model.coordinates[&rod.coordinate].actuator;
                        sample.push(model.simulation.actuator_state(drive).unwrap().2);
                    }
                }
                assert!(sample.iter().all(|v| v.is_finite()));
                trace.push(sample);
            }
            assert!(
                max_length_error < 1e-4,
                "{mode:?} at {dt}: {max_length_error}"
            );
            assert!(max_angle_error < 0.1, "{mode:?} at {dt}: {max_angle_error}");
            runs.push((trace, max_length_error, max_angle_error));
        }
        let mut peak_angle_delta = 0.0_f64;
        let mut peak_torque_delta = 0.0_f64;
        for (explicit, reduced) in runs[0].0.iter().zip(&runs[1].0) {
            for (index, (a, b)) in explicit.iter().zip(reduced).enumerate() {
                if index % 4 < 2 {
                    peak_angle_delta = peak_angle_delta.max((a - b).abs());
                } else {
                    peak_torque_delta = peak_torque_delta.max((a - b).abs());
                }
            }
        }
        eprintln!(
            "fixed shin {dt} s: angle delta {peak_angle_delta:.5} rad, actuator torque delta {peak_torque_delta:.5} N m, length error {:.3e} / {:.3e} m",
            runs[0].1, runs[1].1
        );
        assert!(peak_angle_delta < 0.05 && peak_torque_delta < 1.0);
    }
}

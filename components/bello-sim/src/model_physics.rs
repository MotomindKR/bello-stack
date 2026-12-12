use anyhow::{Context, Result, ensure};
use mujoco_rs::prelude::*;
use serde::Deserialize;
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PhysicsConfig {
    pub allow_mesh_collisions: bool,
    pub additional_inertias: Vec<AdditionalInertia>,
    pub joint_dynamics: BTreeMap<String, JointDynamics>,
    pub collision_exclusions: Vec<[String; 2]>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AdditionalInertia {
    pub frame: String,
    pub mass_kg: f64,
    pub center_m: [f64; 3],
    pub diagonal_kg_m2: [f64; 3],
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointDynamics {
    pub damping: Option<f64>,
    pub armature: Option<f64>,
    pub frictionloss: Option<f64>,
    #[serde(default)]
    pub limit_margin: f64,
    pub limit_time_constant: Option<f64>,
}

pub(crate) fn apply_physics(spec: &mut MjSpec, config: &PhysicsConfig) -> Result<f64> {
    let mut frames = BTreeSet::new();
    let mut mass = 0.;
    for inertia in &config.additional_inertias {
        ensure!(
            frames.insert(&inertia.frame),
            "duplicate additional inertia"
        );
        let diagonal = inertia.diagonal_kg_m2;
        ensure!(
            inertia.mass_kg.is_finite()
                && inertia.mass_kg > 0.
                && inertia.center_m.iter().all(|v| v.is_finite())
                && diagonal.iter().all(|v| v.is_finite() && *v > 0.)
                && (0..3).all(|i| diagonal[i] <= diagonal[(i + 1) % 3] + diagonal[(i + 2) % 3]),
            "invalid additional inertia for {}",
            inertia.frame
        );
        let body = spec
            .body_mut(&inertia.frame)
            .context("additional inertia frame missing")?;
        ensure!(
            body.mass() == 0.,
            "additional inertia cannot replace existing inertia"
        );
        body.set_explicitinertial(true);
        body.set_mass(inertia.mass_kg);
        body.with_ipos(inertia.center_m)
            .with_iquat([1., 0., 0., 0.])
            .with_inertia(diagonal);
        mass += inertia.mass_kg;
    }
    for [a, b] in &config.collision_exclusions {
        ensure!(
            a != b && spec.body(a).is_some() && spec.body(b).is_some(),
            "invalid collision exclusion"
        );
        let exclude = spec.add_exclude();
        exclude.set_bodyname1(a);
        exclude.set_bodyname2(b);
    }
    Ok(mass)
}

pub(crate) fn apply_joint_dynamics(spec: &mut MjSpec, config: &PhysicsConfig) -> Result<()> {
    for (name, dynamics) in &config.joint_dynamics {
        ensure!(
            [dynamics.damping, dynamics.armature, dynamics.frictionloss]
                .into_iter()
                .flatten()
                .chain([dynamics.limit_margin])
                .all(|v| v.is_finite() && v >= 0.),
            "invalid joint dynamics for {name}"
        );
        let joint = spec
            .joint_mut(name)
            .context("joint dynamics names missing joint")?;
        if dynamics.limit_margin > 0. {
            let range = joint.range();
            ensure!(
                2. * dynamics.limit_margin < range[1] - range[0],
                "joint limit margin is too large for {name}"
            );
        }
        if let Some(seconds) = dynamics.limit_time_constant {
            ensure!(
                seconds.is_finite() && seconds > 0.,
                "invalid joint limit time constant"
            );
            joint.with_solref_limit([seconds, 1.]);
        }
        if let Some(damping) = dynamics.damping {
            joint.with_damping([damping, 0., 0.]);
        }
        if let Some(armature) = dynamics.armature {
            joint.with_armature(armature);
        }
        if let Some(frictionloss) = dynamics.frictionloss {
            joint.with_frictionloss(frictionloss);
        }
        joint.with_margin(dynamics.limit_margin);
    }
    Ok(())
}

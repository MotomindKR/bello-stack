use std::collections::BTreeMap;

use anyhow::{Context, Result, ensure};
use bello_robot_description::RobotDescription;
use mujoco_rs::prelude::*;
use mujoco_rs::wrappers::mj_model::traits::ModelType;
use nalgebra::{Matrix3, Point3, Unit, UnitQuaternion, Vector3};
use serde::Deserialize;

mod dual_crank;
pub(crate) use dual_crank::add_dual_cranks;

#[derive(Debug, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct LinkageConfig {
    #[serde(alias = "ankles")]
    pub dual_cranks: RodModel,
    pub grippers: RodModel,
}

#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum RodModel {
    #[default]
    ExplicitRods,
    PinToPin,
}

enum Closure {
    Connect(ExplicitRod),
    Distance { tendon: String },
}

struct ExplicitRod {
    tip: String,
    ball_joint: Option<String>,
}

pub(crate) struct RodClosure {
    name: String,
    crank_pin: String,
    driven_pin: String,
    length: f64,
    closure: Closure,
}

impl RodClosure {
    fn add(
        spec: &mut MjSpec,
        name: String,
        crank_pin: String,
        driven_pin: String,
        length: f64,
        rod: Option<ExplicitRod>,
    ) -> Result<Self> {
        let closure = if let Some(rod) = rod {
            Closure::Connect(rod)
        } else {
            let tendon = format!("{name}_span");
            let span = spec.add_tendon();
            span.set_name(&tendon)?;
            span.wrap_site(&crank_pin);
            span.wrap_site(&driven_pin);
            Closure::Distance { tendon }
        };
        Ok(Self {
            name,
            crank_pin,
            driven_pin,
            length,
            closure,
        })
    }

    pub(crate) fn constrain(&self, spec: &mut MjSpec, reference: &MjModel) -> Result<()> {
        let equality = spec.add_equality();
        equality.set_name(&self.name)?;
        match &self.closure {
            Closure::Connect(rod) => {
                equality.set_type(MjtEq::mjEQ_CONNECT);
                equality.set_objtype(MjtObj::mjOBJ_SITE);
                equality.set_name1(&rod.tip);
                equality.set_name2(&self.driven_pin);
            }
            Closure::Distance { tendon } => {
                let id = reference
                    .name_to_id(MjtObj::mjOBJ_TENDON, tendon)
                    .context("rod span tendon is missing")?;
                // The equality polynomial measures displacement from the span at qpos0.
                let mut coefficients = [0.; crate::ffi::mjNEQDATA as usize];
                coefficients[0] = self.length - reference.tendon_length0()[id];
                equality.set_type(MjtEq::mjEQ_TENDON);
                equality.set_objtype(MjtObj::mjOBJ_TENDON);
                equality.set_name1(tendon);
                equality.with_data(coefficients);
            }
        }
        equality
            .with_solref([0.004, 1.])
            .with_solimp([0.999, 0.9999, 0.001, 0.5, 2.]);
        Ok(())
    }

    pub(crate) fn aim_ball_joint(&self, home: &mut MjData<&MjModel>) -> Result<()> {
        let Closure::Connect(ExplicitRod {
            tip,
            ball_joint: Some(joint),
        }) = &self.closure
        else {
            return Ok(());
        };
        let model = home.model();
        let joint = model
            .name_to_id(MjtObj::mjOBJ_JOINT, joint)
            .context("rod ball joint is missing")?;
        let address = model.jnt_qposadr()[joint] as usize;
        let tip_id = model
            .name_to_id(MjtObj::mjOBJ_SITE, tip)
            .context("rod tip site is missing")?;
        let local_from_world = Matrix3::from_row_slice(&home.site_xmat()[tip_id]).transpose();
        let crank = site_position(home, &self.crank_pin)?;
        let from = local_from_world * (Vector3::from(home.site_xpos()[tip_id]) - crank);
        let to = local_from_world * (site_position(home, &self.driven_pin)? - crank);
        let rotation = UnitQuaternion::rotation_between(&from, &to).unwrap_or_else(|| {
            let basis = if from.x.abs() < from.y.abs().max(from.z.abs()) {
                Vector3::x()
            } else {
                Vector3::y()
            };
            UnitQuaternion::from_axis_angle(
                &Unit::new_normalize(from.cross(&basis)),
                std::f64::consts::PI,
            )
        });
        home.qpos_mut()[address..address + 4].copy_from_slice(&wxyz(&rotation));
        Ok(())
    }

    pub(crate) fn validate_home<M: ModelType>(&self, data: &MjData<M>) -> Result<()> {
        let crank = site_position(data, &self.crank_pin)?;
        let driven = site_position(data, &self.driven_pin)?;
        let residual = ((crank - driven).norm() - self.length).abs();
        let constraint_error = match &self.closure {
            Closure::Connect(rod) => (site_position(data, &rod.tip)? - driven).norm(),
            Closure::Distance { tendon } => {
                let model = data.model();
                let id = model
                    .name_to_id(MjtObj::mjOBJ_EQUALITY, &self.name)
                    .context("rod equality is missing")?;
                let span_id = model
                    .name_to_id(MjtObj::mjOBJ_TENDON, tendon)
                    .context("rod span tendon is missing")?;
                (model.tendon_length0()[span_id] + model.eq_data()[id][0] - self.length).abs()
            }
        };
        ensure!(
            residual < 1e-7 && constraint_error < 1e-7,
            "home does not assemble {} (span error {residual:.3e} m, constraint error {constraint_error:.3e} m)",
            self.name
        );
        Ok(())
    }
}

fn site_position<M: ModelType>(data: &MjData<M>, name: &str) -> Result<Vector3<f64>> {
    let id = data
        .model()
        .name_to_id(MjtObj::mjOBJ_SITE, name)
        .with_context(|| format!("pin site {name} is missing"))?;
    Ok(data.site_xpos()[id].into())
}

fn add_pin(spec: &mut MjSpec, body: &str, name: &str, position: Vector3<f64>) -> Result<()> {
    spec.body_mut(body)
        .with_context(|| format!("pin body {body} is missing"))?
        .add_site()
        .with_name(name)
        .with_pos(position.into())
        .with_size([0.001; 3]);
    Ok(())
}

fn wxyz(rotation: &UnitQuaternion<f64>) -> [f64; 4] {
    [rotation.w, rotation.i, rotation.j, rotation.k]
}

pub(crate) fn add_grippers(
    spec: &mut MjSpec,
    description: &RobotDescription,
    mode: RodModel,
    initial: &mut BTreeMap<String, f64>,
) -> Result<Vec<RodClosure>> {
    let mut closures = Vec::new();
    let base = description.root_link();
    for linkage in description.slider_cranks() {
        let driver = description.joint(&linkage.driver).unwrap();
        let limits = driver
            .limits
            .as_ref()
            .context("slider-crank driver needs limits")?;
        for side in 0..2 {
            let rod_joint = description.joint(&linkage.rods[side]).unwrap();
            let rod = &rod_joint.child;
            let slider = &description.joint(&linkage.sliders[side]).unwrap().child;
            let rod_tip = Point3::new(linkage.rod_length, 0., 0.);
            let pin = |pose: &BTreeMap<String, f64>| -> Result<Point3<f64>> {
                let root_from_slider = description.link_transform(base, slider, pose)?;
                let root_from_rod = description.link_transform(base, rod, pose)?;
                Ok(root_from_slider.inverse() * root_from_rod * rod_tip)
            };
            let slider_pin = pin(initial)?;
            for q in [limits.lower, limits.upper] {
                let mut pose = initial.clone();
                pose.insert(linkage.driver.clone(), q);
                let a = pin(&pose)?;
                ensure!(
                    (a - slider_pin).norm() < 1e-7,
                    "URDF frames disagree with slider-crank {}",
                    linkage.name
                );
            }
            let crank_site = format!("{}_crank_{side}", linkage.name);
            let slider_site = format!("{}_slider_{side}", linkage.name);
            let rod_site = format!("{}_rod_{side}", linkage.name);
            add_pin(
                spec,
                &rod_joint.parent,
                &crank_site,
                rod_joint.origin.translation.vector,
            )?;
            add_pin(spec, slider, &slider_site, slider_pin.coords)?;
            let tip = match mode {
                RodModel::ExplicitRods => {
                    add_pin(spec, rod, &rod_site, rod_tip.coords)?;
                    Some(ExplicitRod {
                        tip: rod_site,
                        ball_joint: None,
                    })
                }
                RodModel::PinToPin => {
                    // Retain the rod inertia at the assembled neutral pose on its crank.
                    let mut neutral = initial.clone();
                    neutral.insert(
                        linkage.driver.clone(),
                        0.0_f64.clamp(limits.lower, limits.upper),
                    );
                    let pose = description.link_transform(&rod_joint.parent, rod, &neutral)?;
                    let joint = spec
                        .joint_mut(&rod_joint.name)
                        .context("rod joint is missing")?;
                    // No other handle to this joint is live.
                    unsafe {
                        joint.delete()?;
                    }
                    initial.remove(&rod_joint.name);
                    let body = spec.body_mut(rod).context("rod body is missing")?;
                    body.with_pos(pose.translation.vector.into())
                        .with_quat(wxyz(&pose.rotation));
                    while let Some(geom) = body
                        .geom_iter_mut(true)
                        .find(|g| g.contype() == 0 && g.conaffinity() == 0)
                    {
                        // This is the only live handle to the visual geom.
                        unsafe {
                            geom.delete()?;
                        }
                    }
                    None
                }
            };
            closures.push(RodClosure::add(
                spec,
                format!("{}_closure_{side}", linkage.name),
                crank_site,
                slider_site,
                linkage.rod_length,
                tip,
            )?);
        }
    }
    Ok(closures)
}

#[cfg(test)]
mod tests;

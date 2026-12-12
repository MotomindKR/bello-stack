use std::collections::BTreeMap;

use anyhow::{Context, Result, ensure};
use bello_robot_description::RobotDescription;
use mujoco_rs::prelude::*;
use mujoco_rs::wrappers::mj_model::traits::ModelType;
use nalgebra::{Matrix3, Point3, Unit, UnitQuaternion, Vector3};

mod dual_crank;
pub(crate) use dual_crank::add_dual_cranks;

pub(crate) struct RodClosure {
    name: String,
    crank_pin: String,
    driven_pin: String,
    length: f64,
    tip: String,
    ball_joint: Option<String>,
}

impl RodClosure {
    pub(crate) fn install(&self, spec: &mut MjSpec, home: &mut MjData<&MjModel>) -> Result<()> {
        let equality = spec.add_equality();
        equality.set_name(&self.name)?;
        equality.set_type(MjtEq::mjEQ_CONNECT);
        equality.set_objtype(MjtObjBase::mjOBJ_SITE);
        equality.set_name1(&self.tip);
        equality.set_name2(&self.driven_pin);
        if let Some(joint) = &self.ball_joint {
            self.aim_ball_joint(home, joint)?;
        }
        equality
            .with_solref([0.004, 1.])
            .with_solimp([0.999, 0.9999, 0.001, 0.5, 2.]);
        Ok(())
    }

    fn aim_ball_joint(&self, home: &mut MjData<&MjModel>, joint: &str) -> Result<()> {
        let model = home.model();
        let joint = model
            .name_to_id(MjtObjBase::mjOBJ_JOINT, joint)
            .context("rod ball joint is missing")?;
        let address = model.jnt_qposadr()[joint] as usize;
        let tip_id = model
            .name_to_id(MjtObjBase::mjOBJ_SITE, &self.tip)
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
        let constraint_error = (site_position(data, &self.tip)? - driven).norm();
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
        .name_to_id(MjtObjBase::mjOBJ_SITE, name)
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
    initial: &BTreeMap<String, f64>,
) -> Result<Vec<RodClosure>> {
    let mut closures = Vec::new();
    let base = description.root_link();
    for linkage in description.slider_cranks() {
        let driver = description.joint(&linkage.driver).unwrap();
        let limits = driver
            .limits
            .as_ref()
            .context("slider-crank driver needs limits")?;
        let [lower, upper] = [limits.lower, limits.upper].map(|position| {
            let mut pose = initial.clone();
            pose.insert(linkage.driver.clone(), position);
            pose
        });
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
            for pose in [&lower, &upper] {
                ensure!(
                    (pin(pose)? - slider_pin).norm() < 1e-7,
                    "URDF frames disagree with slider-crank {}",
                    linkage.name
                );
            }
            let crank_site = format!("{}_crank_{side}", linkage.name);
            let slider_site = format!("{}_slider_{side}", linkage.name);
            add_pin(
                spec,
                &rod_joint.parent,
                &crank_site,
                rod_joint.origin.translation.vector,
            )?;
            add_pin(spec, slider, &slider_site, slider_pin.coords)?;
            let tip = format!("{}_rod_{side}", linkage.name);
            add_pin(spec, rod, &tip, rod_tip.coords)?;
            closures.push(RodClosure {
                name: format!("{}_closure_{side}", linkage.name),
                crank_pin: crank_site,
                driven_pin: slider_site,
                length: linkage.rod_length,
                tip,
                ball_joint: None,
            });
        }
    }
    Ok(closures)
}

#[cfg(test)]
mod tests;

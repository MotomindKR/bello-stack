use std::collections::BTreeMap;

use anyhow::{Context, Result, ensure};
use bello_robot_description::{DualCrankInertia, DualCrankPose, RobotDescription};
use mujoco_rs::prelude::*;
use mujoco_rs::wrappers::mj_editing::{MjsBody, MjtLimited};
use nalgebra::{Isometry3, Matrix3, Point3, Quaternion, Translation3, UnitQuaternion, Vector3};

use super::{ExplicitRod, RodClosure, RodModel, add_pin, wxyz};

pub(crate) fn add_dual_cranks(
    spec: &mut MjSpec,
    description: &RobotDescription,
    mode: RodModel,
    initial: &mut BTreeMap<String, f64>,
) -> Result<Vec<RodClosure>> {
    let mut closures = Vec::new();
    for linkage in description.dual_cranks() {
        let pitch = description.joint(&linkage.joints[0]).unwrap();
        let roll = description.joint(&linkage.joints[1]).unwrap();
        let pose = DualCrankPose {
            pitch: initial[&pitch.name],
            roll: initial[&roll.name],
        };
        let solution = linkage
            .motors(pose)
            .with_context(|| format!("linkage {} cannot assemble at home", linkage.name))?;
        let base_name = &pitch.parent;
        let output_name = &roll.child;
        let mut base =
            SpatialInertia::from_body(spec.body(base_name).context("missing base body")?);
        let mut output =
            SpatialInertia::from_body(spec.body(output_name).context("missing output body")?);
        for (side, rod) in linkage.rods.iter().enumerate() {
            let crank_name = format!("{}_crank_{side}_body", linkage.name);
            let rod_name = format!("{}_rod_{side}_body", linkage.name);
            let crank_pin = format!("{}_crank_{side}", linkage.name);
            let output_pin = format!("{}_foot_{side}", linkage.name);
            let rod_offset = rod.crank_pin - rod.shaft_origin;
            let crank_frame = pitch.origin
                * Isometry3::translation(
                    rod.shaft_origin.x,
                    rod.shaft_origin.y,
                    rod.shaft_origin.z,
                );
            let rod_frame =
                Isometry3::from_parts(Translation3::from(rod_offset), UnitQuaternion::identity());
            let distal = roll.origin * Point3::from(rod.output_pin);
            let rod_end = rod.length * (distal.coords - rod.crank_pin).normalize();

            let crank_inertia =
                SpatialInertia::from_part(&rod.crank_inertia, &Isometry3::identity());
            let rod_inertia = SpatialInertia::from_part(&rod.rod_inertia, &Isometry3::identity());
            let housing =
                SpatialInertia::from_part(&rod.output_housing_inertia, &Isometry3::identity());
            let shin_hardware =
                SpatialInertia::from_part(&rod.base_inertia, &Isometry3::identity());
            let shin_from_foot = pitch.origin * roll.origin;

            // The released partition has no separate stem estimate. Charge the
            // remaining moving mass, moment, and tensor at neutral to the base.
            let rod_on_shin =
                SpatialInertia::from_part(&rod.rod_inertia, &(crank_frame * rod_frame));
            let mut stem = SpatialInertia::from_part(&rod.crank_inertia, &crank_frame);
            stem.combine(&rod_on_shin, 1.);
            stem.combine(
                &SpatialInertia::from_part(&rod.output_housing_inertia, &shin_from_foot),
                -1.,
            );
            stem.combine(&shin_hardware, -1.);
            base.combine(&shin_hardware, -1.);
            base.combine(&stem, -1.);
            output.combine(&housing, -1.);

            let crank = spec.body_mut(base_name).unwrap().add_body();
            crank.set_name(&crank_name)?;
            crank
                .with_pos(crank_frame.translation.vector.into())
                .with_quat(wxyz(&crank_frame.rotation));
            let (lower, upper) = description
                .coordinate_position_limits(&rod.coordinate)
                .context("linkage motor needs position limits")?;
            let joint = crank.add_joint();
            joint.set_name(&rod.coordinate)?;
            joint
                .with_type(MjtJoint::mjJNT_HINGE)
                .with_ref(rod.neutral)
                .with_axis((rod.direction * *rod.shaft_axis).into())
                .with_range([lower, upper])
                .with_limited(MjtLimited::mjLIMITED_TRUE);
            initial.insert(rod.coordinate.clone(), solution.motors[side]);

            crank_inertia.apply(crank)?;
            let explicit_rod = match mode {
                RodModel::ExplicitRods => {
                    let body = crank.add_body();
                    body.set_name(&rod_name)?;
                    body.with_pos(rod_offset.into());
                    rod_inertia.apply(body)?;
                    let joint = body.add_joint();
                    let ball_joint = format!("{}_rod_{side}_ball", linkage.name);
                    joint.set_name(&ball_joint)?;
                    joint.set_type(MjtJoint::mjJNT_BALL);
                    let tip = format!("{}_rod_{side}", linkage.name);
                    add_pin(spec, &rod_name, &tip, rod_end)?;
                    Some(ExplicitRod {
                        tip,
                        ball_joint: Some(ball_joint),
                    })
                }
                RodModel::PinToPin => {
                    base.combine(&rod_on_shin, 1.);
                    None
                }
            };
            add_pin(spec, &crank_name, &crank_pin, rod_offset)?;
            add_pin(spec, output_name, &output_pin, rod.output_pin)?;
            closures.push(RodClosure::add(
                spec,
                format!("{}_closure_{side}", linkage.name),
                crank_pin,
                output_pin,
                rod.length,
                explicit_rod,
            )?);
        }
        base.apply(spec.body_mut(base_name).unwrap())?;
        output.apply(spec.body_mut(output_name).unwrap())?;
    }
    Ok(closures)
}

struct SpatialInertia {
    mass: f64,
    first_moment: Vector3<f64>,
    origin_tensor: Matrix3<f64>,
}

impl SpatialInertia {
    fn new(mass: f64, com: Vector3<f64>, com_tensor: Matrix3<f64>) -> Self {
        Self {
            mass,
            first_moment: mass * com,
            origin_tensor: com_tensor + mass * parallel_axis(&com),
        }
    }

    fn from_part(part: &DualCrankInertia, frame: &Isometry3<f64>) -> Self {
        let com = *frame * Point3::from(part.com);
        let rotation = frame.rotation.to_rotation_matrix();
        let tensor = rotation.matrix() * part.tensor * rotation.matrix().transpose();
        Self::new(part.mass, com.coords, tensor)
    }

    fn from_body(body: &MjsBody) -> Self {
        let &[xx, yy, zz, xy, xz, yz] = body.fullinertia();
        let tensor = if xx.is_finite() {
            Matrix3::new(xx, xy, xz, xy, yy, yz, xz, yz, zz)
        } else {
            let &[w, x, y, z] = body.iquat();
            let rotation = UnitQuaternion::new_normalize(Quaternion::new(w, x, y, z));
            let rotation = rotation.to_rotation_matrix();
            rotation.matrix()
                * Matrix3::from_diagonal(&Vector3::from(*body.inertia()))
                * rotation.matrix().transpose()
        };
        Self::new(body.mass(), (*body.ipos()).into(), tensor)
    }

    fn combine(&mut self, other: &Self, sign: f64) {
        self.mass += sign * other.mass;
        self.first_moment += sign * other.first_moment;
        self.origin_tensor += sign * other.origin_tensor;
    }

    fn apply(self, body: &mut MjsBody) -> Result<()> {
        ensure!(
            self.mass.is_finite() && self.mass > 0.,
            "invalid linkage mass on {}",
            body.name()
        );
        let com = self.first_moment / self.mass;
        let tensor = self.origin_tensor - self.mass * parallel_axis(&com);
        let principal = tensor.symmetric_eigen().eigenvalues;
        ensure!(
            principal.iter().all(|v| v.is_finite() && *v > 0.)
                && 2. * principal.max() <= principal.sum(),
            "invalid linkage inertia on {}",
            body.name()
        );
        body.set_explicitinertial(true);
        body.set_mass(self.mass);
        body.with_ipos(com.into()).with_fullinertia([
            tensor[(0, 0)],
            tensor[(1, 1)],
            tensor[(2, 2)],
            tensor[(0, 1)],
            tensor[(0, 2)],
            tensor[(1, 2)],
        ]);
        Ok(())
    }
}

fn parallel_axis(com: &Vector3<f64>) -> Matrix3<f64> {
    Matrix3::identity() * com.norm_squared() - com * com.transpose()
}

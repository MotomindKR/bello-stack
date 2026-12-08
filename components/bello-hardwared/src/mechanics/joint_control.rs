use std::collections::HashMap;

use bello_robot_description::{CoordinateState, DualCrankPose, JointState};

use super::{DualCrankFeedbackState, JointMotorCommands, MechanicalEnvelope};
use crate::domain::{CommandError, ImpedanceCommand, JointCommand, MotorGains, MotorName};

impl MechanicalEnvelope {
    pub(crate) fn commandable_joints(&self) -> &[String] {
        &self.commandable_joints
    }

    fn validate_joint_targets(
        &self,
        targets: &HashMap<String, JointCommand>,
    ) -> Result<(), CommandError> {
        if self.commandable_joints.is_empty() {
            return Err(CommandError::JointControlUnavailable);
        }
        for (joint, target) in targets {
            if self.commandable_joints.binary_search(joint).is_err() {
                return Err(CommandError::InvalidJointCommand(format!(
                    "unknown joint {joint:?}"
                )));
            }
            for (field, value) in [
                ("position", target.position),
                ("velocity", target.velocity),
                ("torque_feedforward", target.torque_feedforward),
            ] {
                if !value.is_finite() {
                    return Err(CommandError::InvalidJointCommand(format!(
                        "joint {joint:?} has non-finite {field}"
                    )));
                }
            }
        }
        if targets.len() != self.commandable_joints.len() {
            return Err(CommandError::IncompleteGroup);
        }
        Ok(())
    }

    pub(crate) fn joint_motor_commands(
        &self,
        targets: &HashMap<String, JointCommand>,
        motor_gains: &HashMap<MotorName, MotorGains>,
    ) -> Result<JointMotorCommands, CommandError> {
        self.validate_joint_targets(targets)?;
        let mut commands = HashMap::with_capacity(motor_gains.len());
        let mut insert =
            |motor: &MotorName, state: CoordinateState, torque| -> Result<(), CommandError> {
                commands.insert(
                    motor.clone(),
                    motor_command(state, torque, &motor_gains[motor])?,
                );
                Ok(())
            };

        for drive in &self.direct {
            let target = &targets[&drive.joint];
            insert(
                &drive.motor,
                CoordinateState {
                    position: target.position,
                    velocity: target.velocity,
                },
                target.torque_feedforward,
            )?;
        }

        for drive in &self.parallel {
            let target = &targets[&drive.joint.name];
            let reference = reference_state(target);
            // Each transmission supplies an equal share of the joint feedforward torque.
            let joint_share = target.torque_feedforward / drive.motors.len() as f64;
            for (motor, mapping) in drive.motors.iter().zip(&drive.mappings) {
                insert(
                    motor,
                    mapping.motor_state(reference),
                    joint_share / mapping.reduction,
                )?;
            }
        }

        for drive in &self.differentials {
            let [first, second] = &drive.transmission.joints;
            let targets = [&targets[first], &targets[second]];
            let references = drive
                .transmission
                .motor_states(targets.map(reference_state));
            let torques = drive
                .transmission
                .motor_torques(targets.map(|target| target.torque_feedforward));
            for ((motor, reference), torque) in drive.motors.iter().zip(references).zip(torques) {
                insert(motor, reference, torque)?;
            }
        }

        let mut ankle_feedforward = Vec::with_capacity(self.dual_cranks.len());
        for drive in &self.dual_cranks {
            let [pitch, roll] = drive.linkage.joints.each_ref().map(|joint| &targets[joint]);
            let reference = drive
                .linkage
                .reference_motors(DualCrankPose {
                    pitch: pitch.position,
                    roll: roll.position,
                })
                .map_err(|error| {
                    CommandError::InvalidJointCommand(format!(
                        "dual-crank {:?} target: {error}",
                        drive.linkage.name
                    ))
                })?;
            let velocities = reference.motor_velocity([pitch.velocity, roll.velocity]);
            for (index, motor) in drive.motors.iter().enumerate() {
                insert(
                    motor,
                    CoordinateState {
                        position: reference.motors[index],
                        velocity: velocities[index],
                    },
                    0.0,
                )?;
            }
            ankle_feedforward.push([pitch.torque_feedforward, roll.torque_feedforward]);
        }
        Ok(JointMotorCommands {
            commands,
            ankle_feedforward,
        })
    }

    /// Resolve retained joint feedforward at the latest measured dual-crank pose.
    pub(crate) fn dual_crank_feedforward(
        &self,
        effort: &[[f64; 2]],
        state: &DualCrankFeedbackState,
        mut write: impl FnMut(&MotorName, f64),
    ) -> Result<(), CommandError> {
        if effort.len() != self.dual_cranks.len() {
            return Err(CommandError::IncompleteGroup);
        }
        for (index, (drive, effort)) in self.dual_cranks.iter().zip(effort).enumerate() {
            let measured = state
                .0
                .get(index)
                .and_then(Option::as_ref)
                .ok_or(CommandError::StaleJointFeedback)?;
            let torques = measured.motor_torque(*effort);
            if !torques.iter().all(|torque| torque.is_finite()) {
                return Err(CommandError::InvalidJointCommand(format!(
                    "dual-crank {:?} computes non-finite motor torque",
                    drive.linkage.name
                )));
            }
            for (motor, torque) in drive.motors.iter().zip(torques) {
                write(motor, torque);
            }
        }
        Ok(())
    }
}

fn reference_state(target: &JointCommand) -> JointState {
    JointState {
        position: target.position,
        velocity: target.velocity,
    }
}

fn motor_command(
    reference: CoordinateState,
    torque: f64,
    gains: &MotorGains,
) -> Result<ImpedanceCommand, CommandError> {
    for (field, value) in [
        ("position", reference.position),
        ("velocity", reference.velocity),
        ("torque", torque),
    ] {
        if !value.is_finite() {
            return Err(CommandError::InvalidJointCommand(format!(
                "motor {} computes non-finite {field}",
                gains.motor
            )));
        }
    }
    Ok(ImpedanceCommand {
        position: reference.position,
        velocity: reference.velocity,
        torque,
        kp: gains.kp,
        kd: gains.kd,
    })
}

#[cfg(test)]
mod tests;

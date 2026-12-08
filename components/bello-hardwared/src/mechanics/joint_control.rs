use std::collections::HashMap;

use bello_robot_description::{CoordinateState, JointState};

use super::{DualCrankFeedbackState, MechanicalEnvelope};
use crate::domain::{CommandError, ImpedanceCommand, MotorName};
use crate::hardware::robstride::Feedback;

impl MechanicalEnvelope {
    pub(crate) fn commandable_joints(&self) -> &[String] {
        &self.commandable_joints
    }

    pub(crate) fn validate_joint_targets(
        &self,
        targets: &HashMap<String, ImpedanceCommand>,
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
                ("torque", target.torque),
                ("kp", target.kp),
                ("kd", target.kd),
            ] {
                if !value.is_finite() {
                    return Err(CommandError::InvalidJointCommand(format!(
                        "joint {joint:?} has non-finite {field}"
                    )));
                }
            }
            if target.kp < 0.0 || target.kd < 0.0 {
                return Err(CommandError::InvalidJointCommand(format!(
                    "joint {joint:?} has a negative impedance gain"
                )));
            }
        }
        if targets.len() != self.commandable_joints.len() {
            return Err(CommandError::IncompleteGroup);
        }
        Ok(())
    }

    pub(crate) fn joint_efforts(
        &self,
        targets: &HashMap<String, ImpedanceCommand>,
        feedback: impl Fn(&MotorName) -> Option<Feedback>,
        dual_crank_state: &mut DualCrankFeedbackState,
    ) -> Result<HashMap<MotorName, ImpedanceCommand>, CommandError> {
        self.validate_joint_targets(targets)?;
        let read = |motor: &MotorName| {
            let sample = feedback(motor).ok_or(CommandError::StaleJointFeedback)?;
            if !sample.position.is_finite() || !sample.velocity.is_finite() {
                return Err(CommandError::InvalidJointFeedback(format!(
                    "motor {motor} has non-finite position or velocity"
                )));
            }
            Ok(CoordinateState {
                position: sample.position,
                velocity: sample.velocity,
            })
        };
        let mut commands = HashMap::with_capacity(self.motor_damping_kd.len());
        for drive in &self.direct {
            let measured = read(&drive.motor)?;
            let effort = joint_effort(
                &drive.joint,
                targets[&drive.joint],
                JointState {
                    position: measured.position,
                    velocity: measured.velocity,
                },
            )?;
            commands.insert(
                drive.motor.clone(),
                motor_command(&drive.motor, measured.position, effort)?,
            );
        }

        for drive in &self.parallel {
            let measured = drive
                .motors
                .iter()
                .zip(&drive.mappings)
                .map(|(motor, mapping)| {
                    let coordinate = read(motor)?;
                    Ok((coordinate, mapping.resolve(coordinate)))
                })
                .collect::<Result<Vec<_>, CommandError>>()?;
            drive
                .validate_feedback_positions(measured.iter().map(|(_, state)| *state))
                .map_err(|error| CommandError::InvalidJointFeedback(error.to_string()))?;

            // Fit the shared position and velocity to the measured shaft coordinates.
            let reduction_scale = drive
                .mappings
                .iter()
                .map(|mapping| mapping.reduction.abs())
                .fold(0.0, f64::max);
            let (mut position, mut velocity, mut weight_sum) = (0.0, 0.0, 0.0);
            for ((_, state), mapping) in measured.iter().zip(&drive.mappings) {
                let weight = (mapping.reduction / reduction_scale).powi(2);
                position += weight * state.position;
                velocity += weight * state.velocity;
                weight_sum += weight;
            }
            let joint = &drive.joint.name;
            let effort = joint_effort(
                joint,
                targets[joint],
                JointState {
                    position: position / weight_sum,
                    velocity: velocity / weight_sum,
                },
            )?;
            // Each transmission supplies an equal share of the output joint effort.
            let joint_share = effort / drive.motors.len() as f64;
            for ((motor, mapping), (coordinate, _)) in
                drive.motors.iter().zip(&drive.mappings).zip(measured)
            {
                commands.insert(
                    motor.clone(),
                    motor_command(motor, coordinate.position, joint_share / mapping.reduction)?,
                );
            }
        }

        for drive in &self.differentials {
            let measured = [read(&drive.motors[0])?, read(&drive.motors[1])?];
            let states = drive.transmission.resolve_pair(measured);
            drive
                .validate_feedback_positions(&states)
                .map_err(|error| CommandError::InvalidJointFeedback(error.to_string()))?;
            let [first, second] = &drive.transmission.joints;
            let torques = drive.transmission.motor_torques([
                joint_effort(first, targets[first], states[0])?,
                joint_effort(second, targets[second], states[1])?,
            ]);
            for ((motor, state), torque) in drive.motors.iter().zip(measured).zip(torques) {
                commands.insert(motor.clone(), motor_command(motor, state.position, torque)?);
            }
        }

        dual_crank_state.0.resize(self.dual_cranks.len(), None);
        for (drive, previous) in self.dual_cranks.iter().zip(&mut dual_crank_state.0) {
            let measured = [read(&drive.motors[0])?, read(&drive.motors[1])?];
            let solved = drive
                .solve_feedback(measured.map(|state| state.position), previous)
                .map_err(|error| CommandError::InvalidJointFeedback(error.to_string()))?;
            let [pitch_velocity, roll_velocity] =
                solved.joint_velocity(measured.map(|state| state.velocity));
            let [pitch, roll] = &drive.linkage.joints;
            let torques = solved.motor_torque([
                joint_effort(
                    pitch,
                    targets[pitch],
                    JointState {
                        position: solved.pose.pitch,
                        velocity: pitch_velocity,
                    },
                )?,
                joint_effort(
                    roll,
                    targets[roll],
                    JointState {
                        position: solved.pose.roll,
                        velocity: roll_velocity,
                    },
                )?,
            ]);
            for ((motor, state), torque) in drive.motors.iter().zip(measured).zip(torques) {
                commands.insert(motor.clone(), motor_command(motor, state.position, torque)?);
            }
        }
        Ok(commands)
    }
}

fn joint_effort(
    joint: &str,
    target: ImpedanceCommand,
    measured: JointState,
) -> Result<f64, CommandError> {
    if !measured.position.is_finite() || !measured.velocity.is_finite() {
        return Err(CommandError::InvalidJointFeedback(format!(
            "joint {joint:?} resolves to non-finite position or velocity"
        )));
    }
    let correction = |gain, desired, actual| {
        if gain == 0.0 {
            0.0
        } else {
            gain * (desired - actual)
        }
    };
    let effort = target.torque
        + correction(target.kp, target.position, measured.position)
        + correction(target.kd, target.velocity, measured.velocity);
    if !effort.is_finite() {
        return Err(CommandError::InvalidJointCommand(format!(
            "joint {joint:?} computes non-finite effort"
        )));
    }
    Ok(effort)
}

fn motor_command(
    motor: &MotorName,
    position: f64,
    torque: f64,
) -> Result<ImpedanceCommand, CommandError> {
    if !torque.is_finite() {
        return Err(CommandError::InvalidJointCommand(format!(
            "motor {motor} computes non-finite torque"
        )));
    }
    Ok(ImpedanceCommand {
        position,
        torque,
        ..ImpedanceCommand::default()
    })
}

#[cfg(test)]
mod tests;

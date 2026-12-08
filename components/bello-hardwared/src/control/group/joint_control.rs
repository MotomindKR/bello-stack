use std::collections::HashMap;
use std::time::Instant;

use super::GroupController;
use crate::config::FaultCause;
use crate::control::command_policy::check_torque;
use crate::domain::{CommandError, ImpedanceCommand, JointCommand, MotorGains, MotorName};

pub(super) struct JointControl {
    ankle_feedforward: Vec<[f64; 2]>,
    pub(super) feedback_deadline: Instant,
}

impl GroupController {
    pub(super) fn prepare_joint_control(
        &mut self,
        commands: Vec<JointCommand>,
        motor_gains: Vec<MotorGains>,
    ) -> Result<(HashMap<MotorName, ImpedanceCommand>, JointControl), CommandError> {
        if motor_gains.len() != self.motors.len() {
            return Err(CommandError::IncompleteGroup);
        }
        let mut targets = HashMap::with_capacity(commands.len());
        for command in commands {
            if targets.insert(command.joint.clone(), command).is_some() {
                return Err(CommandError::IncompleteGroup);
            }
        }
        let mut gains = HashMap::with_capacity(motor_gains.len());
        for gain in motor_gains {
            if gains.insert(gain.motor.clone(), gain).is_some() {
                return Err(CommandError::IncompleteGroup);
            }
        }
        for motor in &self.motors {
            let spec = &motor.controller.spec;
            let gain = gains.get(&spec.name).ok_or(CommandError::IncompleteGroup)?;
            if !(spec.limits.kp_min..=spec.limits.kp_max).contains(&gain.kp)
                || !(spec.limits.kd_min..=spec.limits.kd_max).contains(&gain.kd)
            {
                return Err(CommandError::InvalidJointCommand(format!(
                    "motor {} gains outside its drive range",
                    spec.name
                )));
            }
        }
        let mut mapped = self
            .spec
            .mechanical
            .joint_motor_commands(&targets, &gains)?;
        let (torques, feedback_deadline) =
            self.measured_ankle_torques(&mapped.ankle_feedforward)?;
        for (motor, torque) in torques {
            mapped
                .commands
                .get_mut(&motor)
                .expect("ankle motor in group")
                .torque = torque;
        }
        Ok((
            mapped.commands,
            JointControl {
                ankle_feedforward: mapped.ankle_feedforward,
                feedback_deadline,
            },
        ))
    }

    fn measured_ankle_torques(
        &mut self,
        ankle_feedforward: &[[f64; 2]],
    ) -> Result<(HashMap<MotorName, f64>, Instant), CommandError> {
        let mut samples = HashMap::with_capacity(self.motors.len());
        let mut oldest = Instant::now();
        for motor in &self.motors {
            let sample = motor
                .controller
                .feedback()
                .ok_or(CommandError::StaleJointFeedback)?;
            if !sample.value.position.is_finite() || !sample.value.velocity.is_finite() {
                return Err(CommandError::InvalidJointFeedback(format!(
                    "motor {} has non-finite position or velocity",
                    motor.controller.spec.name
                )));
            }
            oldest = oldest.min(sample.received);
            samples.insert(&motor.controller.spec.name, sample.value);
        }
        let deadline = oldest + self.spec.feedback_timeout;
        if Instant::now() >= deadline {
            return Err(CommandError::StaleJointFeedback);
        }
        self.spec
            .mechanical
            .track_feedback_positions(
                |motor| samples.get(motor).copied(),
                &mut self.dual_crank_feedback,
            )
            .map_err(|error| CommandError::InvalidJointFeedback(error.to_string()))?;
        let mut torques = HashMap::with_capacity(2 * ankle_feedforward.len());
        self.spec.mechanical.dual_crank_feedforward(
            ankle_feedforward,
            &self.dual_crank_feedback,
            |motor, torque| {
                torques.insert(motor.clone(), torque);
            },
        )?;
        Ok((torques, deadline))
    }

    pub(super) fn refresh_joint_commands(&mut self) -> Result<(), (FaultCause, String)> {
        let Some(mut joint) = self.joint_control.take() else {
            return Ok(());
        };
        let (torques, deadline) = self
            .measured_ankle_torques(&joint.ankle_feedforward)
            .map_err(|error| {
                let cause = match error {
                    CommandError::StaleJointFeedback => FaultCause::StaleFeedback,
                    CommandError::InvalidJointFeedback(_) => FaultCause::SafePosition,
                    _ => FaultCause::CommandLimit,
                };
                (cause, error.to_string())
            })?;
        for motor in &mut self.motors {
            let spec = &motor.controller.spec;
            if let Some(&torque) = torques.get(&spec.name) {
                if let Some(issue) = check_torque(torque, spec) {
                    return Err((
                        FaultCause::CommandLimit,
                        format!("{}: {}", spec.name, issue.detail),
                    ));
                }
                motor.command.as_mut().expect("active joint command").torque = torque;
            }
        }
        joint.feedback_deadline = deadline;
        self.joint_control = Some(joint);
        Ok(())
    }
}

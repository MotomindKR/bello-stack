use std::collections::{HashMap, HashSet};

use anyhow::{Context, Result, bail};
use bello_robot_description::{
    CoordinateState, DifferentialTransmission, DualCrank, DualCrankSolution, JointKind,
    JointLimits, JointState, RobotDescription, SimpleTransmission,
};

use crate::domain::{ImpedanceCommand, MotorName, SafetyViolation};
use crate::hardware::robstride::{Feedback, MotorSpec};

mod joint_control;

#[derive(Clone, Debug)]
struct JointEnvelope {
    name: String,
    lower: f64,
    upper: f64,
    velocity: f64,
}

impl JointEnvelope {
    fn from_description(description: &RobotDescription, name: &str) -> Result<Self> {
        let joint = description
            .joint(name)
            .with_context(|| format!("robot description has no joint {name:?}"))?;
        if !matches!(joint.kind, JointKind::Revolute | JointKind::Prismatic) {
            bail!("controlled coordinate {name:?} resolves to a fixed joint");
        }
        let limits = joint
            .limits
            .as_ref()
            .with_context(|| format!("controlled joint {name:?} has no mechanical limits"))?;
        Ok(Self::new(name, limits))
    }

    fn new(name: &str, limits: &JointLimits) -> Self {
        Self {
            name: name.to_owned(),
            lower: limits.lower,
            upper: limits.upper,
            velocity: limits.velocity,
        }
    }
}

#[derive(Clone, Debug)]
struct DifferentialEnvelope {
    transmission: DifferentialTransmission,
    motors: [MotorName; 2],
    joints: [JointEnvelope; 2],
    feedback_position_tolerance: [f64; 2],
}

impl DifferentialEnvelope {
    fn validate_feedback_positions(
        &self,
        states: &[JointState; 2],
    ) -> Result<(), FeedbackViolation> {
        for ((state, joint), tolerance) in states
            .iter()
            .zip(&self.joints)
            .zip(self.feedback_position_tolerance)
        {
            if !(joint.lower - tolerance..=joint.upper + tolerance).contains(&state.position) {
                return Err(FeedbackViolation::UnsafePosition(format!(
                    "differential {:?} feedback resolves joint {:?} position {:.4} outside URDF limit [{:.4}, {:.4}] (feedback tolerance {:.6})",
                    self.transmission.name,
                    joint.name,
                    state.position,
                    joint.lower,
                    joint.upper,
                    tolerance,
                )));
            }
        }
        Ok(())
    }
}

#[derive(Clone, Debug)]
struct DualCrankEnvelope {
    linkage: DualCrank,
    motors: [MotorName; 2],
}

impl DualCrankEnvelope {
    fn solve_feedback(
        &self,
        positions: [f64; 2],
        previous: &mut Option<DualCrankSolution>,
    ) -> Result<DualCrankSolution, FeedbackViolation> {
        if let Some(solved) = previous.filter(|solved| solved.motors == positions) {
            return Ok(solved);
        }
        let solved = self
            .linkage
            .solve(positions, previous.map(|solved| solved.pose))
            .map_err(|error| {
                FeedbackViolation::UnsafePosition(format!(
                    "dual-crank {:?} feedback: {error}",
                    self.linkage.name
                ))
            })?;
        *previous = Some(solved);
        Ok(solved)
    }
}

#[derive(Clone, Debug)]
struct DirectDrive {
    motor: MotorName,
    joint: String,
}

#[derive(Clone, Debug)]
struct ParallelEnvelope {
    mappings: Vec<SimpleTransmission>,
    motors: Vec<MotorName>,
    joint: JointEnvelope,
    feedback_position_tolerance: f64,
}

impl ParallelEnvelope {
    fn violation(&self, violation: SafetyViolation, detail: String) -> MechanicalViolation {
        MechanicalViolation {
            motor: self.motors[0].clone(),
            affected_motors: self.motors.clone(),
            violation,
            detail: format!("parallel joint {:?}: {detail}", self.joint.name),
        }
    }

    fn validate_feedback_positions(
        &self,
        states: impl IntoIterator<Item = JointState>,
    ) -> Result<(), FeedbackViolation> {
        let (mut minimum, mut maximum) = (f64::INFINITY, f64::NEG_INFINITY);
        for state in states {
            if !state.position.is_finite() {
                return Err(FeedbackViolation::UnsafePosition(format!(
                    "parallel joint {:?}: feedback resolves to a non-finite position",
                    self.joint.name,
                )));
            }
            minimum = minimum.min(state.position);
            maximum = maximum.max(state.position);
        }
        if maximum - minimum > self.feedback_position_tolerance {
            return Err(FeedbackViolation::UnsafePosition(format!(
                "parallel joint {:?}: encoder disagreement {:.6} exceeds {:.6} rad",
                self.joint.name,
                maximum - minimum,
                self.feedback_position_tolerance,
            )));
        }
        if minimum < self.joint.lower - self.feedback_position_tolerance
            || maximum > self.joint.upper + self.feedback_position_tolerance
        {
            return Err(FeedbackViolation::UnsafePosition(format!(
                "parallel joint {:?}: feedback outside the shared joint envelope",
                self.joint.name,
            )));
        }
        Ok(())
    }
}

#[derive(Clone, Debug)]
pub(crate) struct MechanicalViolation {
    pub(crate) motor: MotorName,
    pub(crate) affected_motors: Vec<MotorName>,
    pub(crate) violation: SafetyViolation,
    pub(crate) detail: String,
}

#[derive(Debug, thiserror::Error)]
pub(crate) enum FeedbackViolation {
    #[error("dual-crank {linkage:?} has no fresh feedback for motor {motor}")]
    MissingDualCrankMotor { linkage: String, motor: MotorName },
    #[error("{0}")]
    UnsafePosition(String),
}

#[derive(Default)]
pub(crate) struct DualCrankFeedbackState(Vec<Option<DualCrankSolution>>);

impl DualCrankFeedbackState {
    pub(crate) fn reset(&mut self) {
        self.0.fill(None);
    }
}

pub(crate) struct JointMotorCommands {
    pub(crate) commands: HashMap<MotorName, ImpedanceCommand>,
    pub(crate) ankle_feedforward: Vec<[f64; 2]>,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct MechanicalEnvelope {
    direct: Vec<DirectDrive>,
    differentials: Vec<DifferentialEnvelope>,
    dual_cranks: Vec<DualCrankEnvelope>,
    parallel: Vec<ParallelEnvelope>,
    commandable_joints: Vec<String>,
    motor_damping_kd: HashMap<MotorName, f64>,
}

impl MechanicalEnvelope {
    pub(crate) fn build(
        description: &RobotDescription,
        group_motors: &[MotorName],
        motors: &HashMap<MotorName, MotorSpec>,
        parallel_feedback_position_tolerance: f64,
    ) -> Result<Self> {
        let group_set = group_motors.iter().cloned().collect::<HashSet<_>>();
        let coordinate_motors = motors
            .values()
            .map(|motor| (motor.coordinate.as_str(), motor.name.clone()))
            .collect::<HashMap<_, _>>();
        let paired_motors = |kind: &str, name: &str, coordinates: [&str; 2]| {
            let [Some(first), Some(second)] =
                coordinates.map(|coordinate| coordinate_motors.get(coordinate))
            else {
                bail!("{kind} {name:?} must have motors for both coordinates {coordinates:?}");
            };
            if !group_set.contains(first) || !group_set.contains(second) {
                bail!("{kind} {name:?} coordinates must belong to one motor group");
            }
            Ok([first.clone(), second.clone()])
        };
        let mut direct = Vec::new();
        let mut differentials = Vec::new();
        let mut dual_cranks = Vec::new();
        let mut parallel = Vec::new();
        let mut used_transmissions = HashSet::new();
        let mut used_dual_cranks = HashSet::new();
        let mut used_simple_joints = HashSet::new();

        for motor_name in group_motors {
            let motor = motors
                .get(motor_name)
                .with_context(|| format!("group refers to unknown motor {motor_name}"))?;
            if let Some(simple) = description.simple_transmission_for_coordinate(&motor.coordinate)
            {
                if !used_simple_joints.insert(simple.joint.as_str()) {
                    continue;
                }
                let mappings: Vec<_> = description
                    .simple_transmissions()
                    .iter()
                    .filter(|t| t.joint == simple.joint)
                    .cloned()
                    .collect();
                let simple_motors = mappings
                    .iter()
                    .map(|t| {
                        let name =
                            coordinate_motors
                                .get(t.coordinate.as_str())
                                .with_context(|| {
                                    format!(
                                        "simple transmission {:?} has no motor for coordinate {:?}",
                                        t.name, t.coordinate
                                    )
                                })?;
                        if !group_set.contains(name) {
                            bail!(
                                "parallel joint {:?} coordinates must belong to one motor group",
                                simple.joint
                            );
                        }
                        Ok(name.clone())
                    })
                    .collect::<Result<Vec<_>>>()?;
                let feedback_position_tolerance = if mappings.len() == 1 {
                    motors[&simple_motors[0]].feedback_position_tolerance
                        / mappings[0].reduction.abs()
                } else {
                    parallel_feedback_position_tolerance
                };
                parallel.push(ParallelEnvelope {
                    mappings,
                    motors: simple_motors,
                    joint: JointEnvelope::from_description(description, &simple.joint)?,
                    feedback_position_tolerance,
                });
            } else if let Some(transmission) =
                description.transmission_for_coordinate(&motor.coordinate)
            {
                if !used_transmissions.insert(transmission.name.as_str()) {
                    continue;
                }
                let paired = paired_motors(
                    "differential transmission",
                    &transmission.name,
                    transmission.coordinates.each_ref().map(String::as_str),
                )?;
                let coordinate_tolerance = paired
                    .each_ref()
                    .map(|motor| motors[motor].feedback_position_tolerance);
                let summed_coordinate_tolerance = coordinate_tolerance[0]
                    / transmission.coordinate_reduction[0].abs()
                    + coordinate_tolerance[1] / transmission.coordinate_reduction[1].abs();
                differentials.push(DifferentialEnvelope {
                    transmission: transmission.clone(),
                    motors: paired,
                    joints: [
                        JointEnvelope::from_description(description, &transmission.joints[0])?,
                        JointEnvelope::from_description(description, &transmission.joints[1])?,
                    ],
                    feedback_position_tolerance: [
                        summed_coordinate_tolerance / (2.0 * transmission.joint_reduction[0].abs()),
                        summed_coordinate_tolerance / (2.0 * transmission.joint_reduction[1].abs()),
                    ],
                });
            } else if let Some(linkage) = description.dual_crank_for_coordinate(&motor.coordinate) {
                if !used_dual_cranks.insert(linkage.name.as_str()) {
                    continue;
                }
                let paired = paired_motors(
                    "dual-crank",
                    &linkage.name,
                    linkage.rods.each_ref().map(|rod| rod.coordinate.as_str()),
                )?;
                dual_cranks.push(DualCrankEnvelope {
                    linkage: linkage.clone(),
                    motors: paired,
                });
            } else if description.coordinate_mapping(&motor.coordinate).is_some() {
                direct.push(DirectDrive {
                    motor: motor_name.clone(),
                    joint: motor.coordinate.clone(),
                });
            }
        }
        let controlled_motors = direct.len()
            + 2 * (differentials.len() + dual_cranks.len())
            + parallel
                .iter()
                .map(|drive| drive.motors.len())
                .sum::<usize>();
        let mut commandable_joints = Vec::new();
        if controlled_motors == group_motors.len() {
            commandable_joints.extend(direct.iter().map(|drive| drive.joint.clone()));
            commandable_joints.extend(parallel.iter().map(|drive| drive.joint.name.clone()));
            commandable_joints.extend(
                differentials
                    .iter()
                    .flat_map(|drive| drive.transmission.joints.clone()),
            );
            commandable_joints.extend(
                dual_cranks
                    .iter()
                    .flat_map(|drive| drive.linkage.joints.clone()),
            );
            commandable_joints.sort_unstable();
        }
        Ok(Self {
            direct,
            differentials,
            dual_cranks,
            parallel,
            commandable_joints,
            motor_damping_kd: group_motors
                .iter()
                .map(|name| (name.clone(), motors[name].fault_damping_kd))
                .collect(),
        })
    }

    pub(crate) fn validate_targets(
        &self,
        commands: &HashMap<MotorName, ImpedanceCommand>,
    ) -> Result<(), MechanicalViolation> {
        for parallel in &self.parallel {
            let states: Vec<_> = parallel
                .mappings
                .iter()
                .zip(&parallel.motors)
                .map(|(mapping, motor)| {
                    let command = commands[motor];
                    mapping.resolve(CoordinateState {
                        position: command.position,
                        velocity: command.velocity,
                    })
                })
                .collect();
            for state in &states {
                validate_joint_target(&parallel.joint, state.position, state.velocity)
                    .map_err(|(violation, detail)| parallel.violation(violation, detail))?;
                if (state.position - states[0].position).abs() > 1e-9 {
                    return Err(parallel.violation(
                        SafetyViolation::PositionLimit,
                        "motor position targets disagree".into(),
                    ));
                }
                if (state.velocity - states[0].velocity).abs() > 1e-9 {
                    return Err(parallel.violation(
                        SafetyViolation::VelocityLimit,
                        "motor velocity targets disagree".into(),
                    ));
                }
            }
        }
        for differential in &self.differentials {
            let pair = differential.motors.each_ref().map(|motor| CoordinateState {
                position: commands[motor].position,
                velocity: commands[motor].velocity,
            });
            let joints = differential.transmission.resolve_pair(pair);
            for (state, joint) in joints.iter().zip(&differential.joints) {
                validate_joint_target(joint, state.position, state.velocity).map_err(
                    |(violation, detail)| MechanicalViolation {
                        motor: differential.motors[0].clone(),
                        affected_motors: differential.motors.to_vec(),
                        violation,
                        detail: format!(
                            "differential {:?}: {detail}",
                            differential.transmission.name
                        ),
                    },
                )?;
            }
        }
        Ok(())
    }

    pub(crate) fn damping_commands(&self) -> HashMap<MotorName, ImpedanceCommand> {
        // Kp, desired velocity and feedforward torque are zero. The drive's
        // local velocity feedback supplies damping even when host feedback is stale.
        self.motor_damping_kd
            .iter()
            .map(|(motor, kd)| {
                (
                    motor.clone(),
                    ImpedanceCommand {
                        kd: *kd,
                        ..Default::default()
                    },
                )
            })
            .collect()
    }

    pub(crate) fn validate_feedback_positions(
        &self,
        feedback: &HashMap<MotorName, Feedback>,
    ) -> Result<(), FeedbackViolation> {
        self.track_feedback_positions(
            |motor| feedback.get(motor).copied(),
            &mut DualCrankFeedbackState::default(),
        )
    }

    pub(crate) fn has_dual_cranks(&self) -> bool {
        !self.dual_cranks.is_empty()
    }

    pub(crate) fn track_feedback_positions(
        &self,
        feedback: impl Fn(&MotorName) -> Option<Feedback>,
        dual_crank_state: &mut DualCrankFeedbackState,
    ) -> Result<(), FeedbackViolation> {
        for parallel in &self.parallel {
            let Some(states) = parallel
                .mappings
                .iter()
                .zip(&parallel.motors)
                .map(|(mapping, motor)| {
                    feedback(motor).map(|sample| {
                        mapping.resolve(CoordinateState {
                            position: sample.position,
                            velocity: sample.velocity,
                        })
                    })
                })
                .collect::<Option<Vec<_>>>()
            else {
                continue;
            };
            parallel.validate_feedback_positions(states)?;
        }
        for differential in &self.differentials {
            let [Some(first), Some(second)] = differential.motors.each_ref().map(&feedback) else {
                continue;
            };
            let joints = differential
                .transmission
                .resolve_pair([first, second].map(|sample| CoordinateState {
                    position: sample.position,
                    velocity: sample.velocity,
                }));
            differential.validate_feedback_positions(&joints)?;
        }
        dual_crank_state.0.resize(self.dual_cranks.len(), None);
        for (envelope, previous) in self.dual_cranks.iter().zip(&mut dual_crank_state.0) {
            let mut position = [0.0; 2];
            for (value, motor) in position.iter_mut().zip(&envelope.motors) {
                *value = feedback(motor)
                    .ok_or_else(|| FeedbackViolation::MissingDualCrankMotor {
                        linkage: envelope.linkage.name.clone(),
                        motor: motor.clone(),
                    })?
                    .position;
            }
            envelope.solve_feedback(position, previous)?;
        }
        Ok(())
    }
}

pub(crate) fn apply_coordinate_limits(
    description: &RobotDescription,
    motor: &mut MotorSpec,
) -> Result<()> {
    let position = description
        .coordinate_position_limits(&motor.coordinate)
        .with_context(|| {
            format!(
                "motor {} coordinate {:?} has no URDF position limits",
                motor.name, motor.coordinate
            )
        })?;
    let velocity = description
        .coordinate_velocity_limit(&motor.coordinate)
        .with_context(|| {
            format!(
                "motor {} coordinate {:?} has no URDF velocity limit",
                motor.name, motor.coordinate
            )
        })?;
    let effort = description
        .coordinate_effort_limit(&motor.coordinate)
        .with_context(|| {
            format!(
                "motor {} coordinate {:?} has no URDF effort limit",
                motor.name, motor.coordinate
            )
        })?;

    motor.limits.position_min = motor.limits.position_min.max(position.0);
    motor.limits.position_max = motor.limits.position_max.min(position.1);
    motor.limits.velocity_min = motor.limits.velocity_min.max(-velocity);
    motor.limits.velocity_max = motor.limits.velocity_max.min(velocity);
    motor.limits.torque_min = motor.limits.torque_min.max(-effort);
    motor.limits.torque_max = motor.limits.torque_max.min(effort);
    motor.health.safe_position_min = motor.health.safe_position_min.max(position.0);
    motor.health.safe_position_max = motor.health.safe_position_max.min(position.1);

    if motor.limits.position_min >= motor.limits.position_max
        || motor.limits.velocity_min >= motor.limits.velocity_max
        || motor.limits.torque_min >= motor.limits.torque_max
        || motor.health.safe_position_min >= motor.health.safe_position_max
        || motor.health.safe_position_min > motor.limits.position_min
        || motor.health.safe_position_max < motor.limits.position_max
    {
        bail!(
            "motor {} configured limits do not overlap the URDF envelope for coordinate {:?}",
            motor.name,
            motor.coordinate
        );
    }
    Ok(())
}

fn validate_joint_target(
    joint: &JointEnvelope,
    position: f64,
    velocity: f64,
) -> Result<(), (SafetyViolation, String)> {
    if !contains_with_roundoff(position, joint.lower, joint.upper) {
        return Err((
            SafetyViolation::PositionLimit,
            format!(
                "joint {:?} target {position:.4} outside URDF limit [{:.4}, {:.4}]",
                joint.name, joint.lower, joint.upper
            ),
        ));
    }
    if !contains_with_roundoff(velocity, -joint.velocity, joint.velocity) {
        return Err((
            SafetyViolation::VelocityLimit,
            format!(
                "joint {:?} target velocity {velocity:.4} exceeds URDF limit {:.4}",
                joint.name, joint.velocity
            ),
        ));
    }
    Ok(())
}

fn contains_with_roundoff(value: f64, lower: f64, upper: f64) -> bool {
    // Resolving coupled shaft targets requires multiple floating-point operations.
    // Allow their roundoff at the joint limits while keeping scalar shaft bounds exact.
    let margin = |bound: f64| 8.0 * f64::EPSILON * bound.abs().max(1.0);
    value.is_finite() && (lower - margin(lower)..=upper + margin(upper)).contains(&value)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn damping_preserves_configured_gain_above_protocol_range() {
        let motor = MotorName::from("motor");
        let envelope = MechanicalEnvelope {
            motor_damping_kd: HashMap::from([(motor.clone(), 200.0)]),
            ..MechanicalEnvelope::default()
        };
        let commands = envelope.damping_commands();
        assert_eq!(commands[&motor].position, 0.0);
        assert_eq!(commands[&motor].kp, 0.0);
        assert_eq!(commands[&motor].velocity, 0.0);
        assert_eq!(commands[&motor].torque, 0.0);
        assert_eq!(commands[&motor].kd, 200.0);
    }
}

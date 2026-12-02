use std::collections::{BTreeMap, HashMap, HashSet};

use anyhow::{Context, Result, bail};
use bello_robot_description::{
    CoordinateState, DifferentialTransmission, DualCrank, DualCrankSolution, JointKind,
    JointLimits, RobotDescription, SimpleTransmission,
};

use crate::domain::{ImpedanceCommand, MotorName, SafetyViolation};
use crate::hardware::robstride::{Feedback, MotorSpec};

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
struct DirectEnvelope {
    motor: MotorName,
    joint: JointEnvelope,
}

#[derive(Clone, Debug)]
struct DifferentialEnvelope {
    transmission: DifferentialTransmission,
    motors: [MotorName; 2],
    joints: [JointEnvelope; 2],
    feedback_position_tolerance: [f64; 2],
}

#[derive(Clone, Debug)]
struct DualCrankEnvelope {
    linkage: DualCrank,
    motors: [MotorName; 2],
    joints: [JointEnvelope; 2],
    motor_position_tolerance: [f64; 2],
}

impl DualCrankEnvelope {
    fn violation(
        &self,
        violation: SafetyViolation,
        detail: impl std::fmt::Display,
    ) -> MechanicalViolation {
        MechanicalViolation {
            motor: self.motors[0].clone(),
            affected_motors: self.motors.to_vec(),
            violation,
            detail: format!("dual-crank {:?}: {detail}", self.linkage.name),
        }
    }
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

#[derive(Clone, Debug, Default)]
pub(crate) struct MechanicalEnvelope {
    direct: Vec<DirectEnvelope>,
    differentials: Vec<DifferentialEnvelope>,
    dual_cranks: Vec<DualCrankEnvelope>,
    parallel: Vec<ParallelEnvelope>,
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
                let transmission_motors = transmission
                    .coordinates
                    .clone()
                    .map(|coordinate| coordinate_motors.get(coordinate.as_str()).cloned());
                let [Some(first), Some(second)] = transmission_motors else {
                    bail!(
                        "differential transmission {:?} must have motors for both coordinates {:?}",
                        transmission.name,
                        transmission.coordinates
                    );
                };
                if !group_set.contains(&first) || !group_set.contains(&second) {
                    bail!(
                        "differential transmission {:?} coordinates must belong to one motor group",
                        transmission.name
                    );
                }
                let coordinate_tolerance = [
                    motors[&first].feedback_position_tolerance,
                    motors[&second].feedback_position_tolerance,
                ];
                let summed_coordinate_tolerance = coordinate_tolerance[0]
                    / transmission.coordinate_reduction[0].abs()
                    + coordinate_tolerance[1] / transmission.coordinate_reduction[1].abs();
                differentials.push(DifferentialEnvelope {
                    transmission: transmission.clone(),
                    motors: [first, second],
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
                let names = [&linkage.rods[0].coordinate, &linkage.rods[1].coordinate]
                    .map(|coordinate| coordinate_motors.get(coordinate.as_str()).cloned());
                let [Some(first), Some(second)] = names else {
                    bail!(
                        "dual-crank {:?} must have motors for both coordinates",
                        linkage.name
                    );
                };
                if !group_set.contains(&first) || !group_set.contains(&second) {
                    bail!(
                        "dual-crank {:?} coordinates must belong to one motor group",
                        linkage.name
                    );
                }
                let motor_position_tolerance = [
                    motors[&first].feedback_position_tolerance,
                    motors[&second].feedback_position_tolerance,
                ];
                dual_cranks.push(DualCrankEnvelope {
                    linkage: linkage.clone(),
                    motors: [first, second],
                    joints: [
                        JointEnvelope::from_description(description, &linkage.joints[0])?,
                        JointEnvelope::from_description(description, &linkage.joints[1])?,
                    ],
                    motor_position_tolerance,
                });
            } else {
                direct.push(DirectEnvelope {
                    motor: motor.name.clone(),
                    joint: JointEnvelope::from_description(description, &motor.coordinate)?,
                });
            }
        }
        Ok(Self {
            direct,
            differentials,
            dual_cranks,
            parallel,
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
        if let Some(motor) = self
            .motor_damping_kd
            .keys()
            .find(|motor| !commands.contains_key(*motor))
        {
            return Err(MechanicalViolation {
                motor: motor.clone(),
                affected_motors: vec![motor.clone()],
                violation: SafetyViolation::PositionLimit,
                detail: "cannot validate an incomplete mechanical command".into(),
            });
        }
        for direct in &self.direct {
            let command = commands[&direct.motor];
            validate_joint_target(&direct.joint, command.position, command.velocity).map_err(
                |(violation, detail)| MechanicalViolation {
                    motor: direct.motor.clone(),
                    affected_motors: vec![direct.motor.clone()],
                    violation,
                    detail,
                },
            )?;
        }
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
            let states = differential
                .transmission
                .coordinates
                .iter()
                .zip(&differential.motors)
                .map(|(coordinate, motor)| {
                    let command = commands[motor];
                    (
                        coordinate.clone(),
                        CoordinateState {
                            position: command.position,
                            velocity: command.velocity,
                        },
                    )
                })
                .collect::<BTreeMap<_, _>>();
            let joints = differential
                .transmission
                .resolve(&states)
                .expect("complete validated differential coordinates");
            for ((_, state), joint) in joints.iter().zip(&differential.joints) {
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
        for envelope in &self.dual_cranks {
            let pair = envelope.motors.each_ref().map(|motor| commands[motor]);
            let solved = envelope
                .linkage
                .solve(pair.map(|command| command.position), None)
                .map_err(|error| envelope.violation(SafetyViolation::PositionLimit, error))?;
            if !envelope.linkage.contains_pose(solved.pose) {
                return Err(envelope.violation(
                    SafetyViolation::PositionLimit,
                    format_args!(
                        "pitch {:.4}, roll {:.4} outside URDF position limits",
                        solved.pose.pitch, solved.pose.roll
                    ),
                ));
            }
            let velocities = solved.joint_velocity(pair.map(|command| command.velocity));
            for (joint, velocity) in envelope.joints.iter().zip(velocities) {
                validate_joint_velocity(joint, velocity)
                    .map_err(|(violation, detail)| envelope.violation(violation, detail))?;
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
        self.track_feedback_positions(feedback, &mut DualCrankFeedbackState::default())
    }

    pub(crate) fn has_dual_cranks(&self) -> bool {
        !self.dual_cranks.is_empty()
    }

    pub(crate) fn track_feedback_positions(
        &self,
        feedback: &HashMap<MotorName, Feedback>,
        dual_crank_state: &mut DualCrankFeedbackState,
    ) -> Result<(), FeedbackViolation> {
        for parallel in &self.parallel {
            let Some(states) = parallel
                .mappings
                .iter()
                .zip(&parallel.motors)
                .map(|(mapping, motor)| {
                    feedback.get(motor).map(|sample| {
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
            let minimum = states
                .iter()
                .map(|state| state.position)
                .fold(f64::INFINITY, f64::min);
            let maximum = states
                .iter()
                .map(|state| state.position)
                .fold(f64::NEG_INFINITY, f64::max);
            if maximum - minimum > parallel.feedback_position_tolerance {
                return Err(FeedbackViolation::UnsafePosition(format!(
                    "parallel joint {:?}: encoder disagreement {:.6} exceeds {:.6} rad",
                    parallel.joint.name,
                    maximum - minimum,
                    parallel.feedback_position_tolerance,
                )));
            }
            if minimum < parallel.joint.lower - parallel.feedback_position_tolerance
                || maximum > parallel.joint.upper + parallel.feedback_position_tolerance
            {
                return Err(FeedbackViolation::UnsafePosition(format!(
                    "parallel joint {:?}: feedback outside the shared joint envelope",
                    parallel.joint.name,
                )));
            }
        }
        for differential in &self.differentials {
            let Some(states) = differential
                .transmission
                .coordinates
                .iter()
                .zip(&differential.motors)
                .map(|(coordinate, motor)| {
                    feedback.get(motor).map(|measured| {
                        (
                            coordinate.clone(),
                            CoordinateState {
                                position: measured.position,
                                velocity: measured.velocity,
                            },
                        )
                    })
                })
                .collect::<Option<BTreeMap<_, _>>>()
            else {
                continue;
            };
            let joints = differential
                .transmission
                .resolve(&states)
                .expect("complete validated differential coordinates");
            for (((_, state), joint), tolerance) in joints
                .iter()
                .zip(&differential.joints)
                .zip(differential.feedback_position_tolerance)
            {
                if state.position < joint.lower - tolerance
                    || state.position > joint.upper + tolerance
                {
                    return Err(FeedbackViolation::UnsafePosition(format!(
                        "differential {:?} feedback resolves joint {:?} position {:.4} outside URDF limit [{:.4}, {:.4}] (feedback tolerance {:.6})",
                        differential.transmission.name,
                        joint.name,
                        state.position,
                        joint.lower,
                        joint.upper,
                        tolerance,
                    )));
                }
            }
        }
        dual_crank_state.0.resize(self.dual_cranks.len(), None);
        for (envelope, previous) in self.dual_cranks.iter().zip(&mut dual_crank_state.0) {
            let mut position = [0.0; 2];
            for (value, motor) in position.iter_mut().zip(&envelope.motors) {
                *value = feedback
                    .get(motor)
                    .ok_or_else(|| FeedbackViolation::MissingDualCrankMotor {
                        linkage: envelope.linkage.name.clone(),
                        motor: motor.clone(),
                    })?
                    .position;
            }
            if previous.is_some_and(|solved| solved.motors == position) {
                continue;
            }
            let solved = envelope
                .linkage
                .solve(position, previous.map(|solved| solved.pose))
                .map_err(|error| {
                    FeedbackViolation::UnsafePosition(format!(
                        "dual-crank {:?} feedback: {error}",
                        envelope.linkage.name
                    ))
                })?;
            let tolerance = solved.joint_position_tolerance(envelope.motor_position_tolerance);
            for ((joint, position), tolerance) in envelope
                .joints
                .iter()
                .zip([solved.pose.pitch, solved.pose.roll])
                .zip(tolerance)
            {
                if !((joint.lower - tolerance)..=(joint.upper + tolerance)).contains(&position) {
                    return Err(FeedbackViolation::UnsafePosition(format!(
                        "dual-crank {:?} feedback resolves joint {:?} position {position:.4} outside URDF limit [{:.4}, {:.4}] (feedback tolerance {tolerance:.6})",
                        envelope.linkage.name, joint.name, joint.lower, joint.upper,
                    )));
                }
            }
            *previous = Some(solved);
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
    if !(joint.lower..=joint.upper).contains(&position) {
        return Err((
            SafetyViolation::PositionLimit,
            format!(
                "joint {:?} target {position:.4} outside URDF limit [{:.4}, {:.4}]",
                joint.name, joint.lower, joint.upper
            ),
        ));
    }
    validate_joint_velocity(joint, velocity)
}

fn validate_joint_velocity(
    joint: &JointEnvelope,
    velocity: f64,
) -> Result<(), (SafetyViolation, String)> {
    if !(-joint.velocity..=joint.velocity).contains(&velocity) {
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

use std::collections::{HashMap, HashSet};
use std::time::{Duration, Instant};

use anyhow::{Context, Result, bail};
use bello_robot_description::{
    CoordinateState, DifferentialTransmission, DualCrank, DualCrankSolution, JointKind,
    JointLimits, RobotDescription, SimpleTransmission,
};

use crate::domain::{ImpedanceCommand, MotorName, SafetyViolation};
use crate::hardware::robstride::{Feedback, FeedbackHistory, MotorSpec, TimedFeedback};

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

#[derive(Clone, Debug)]
struct DualCrankEnvelope {
    linkage: DualCrank,
    motors: [MotorName; 2],
    joints: [JointEnvelope; 2],
    motor_position_tolerance: [f64; 2],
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
    #[error("dual-crank {linkage:?} has no feedback pair within the receive-time skew limit")]
    UnpairedDualCrankFeedback { linkage: String },
    #[error("{0}")]
    UnsafePosition(String),
}

struct ValidatedDualCrankFeedback {
    oldest: Instant,
    newest: Instant,
    solution: DualCrankSolution,
}

#[derive(Clone, Copy)]
struct ShaftPair {
    oldest: Instant,
    newest: Instant,
    position: [f64; 2],
}

#[derive(Default)]
pub(crate) struct DualCrankFeedbackState {
    first_check: Option<Instant>,
    since: Option<Instant>,
    validated: Vec<Option<ValidatedDualCrankFeedback>>,
}

impl DualCrankFeedbackState {
    pub(crate) fn since(since: Instant) -> Self {
        Self {
            since: Some(since),
            ..Self::default()
        }
    }

    pub(crate) fn reset(&mut self) {
        self.first_check = None;
        self.validated.fill_with(|| None);
    }
}

#[derive(Clone, Debug, Default)]
pub(crate) struct MechanicalEnvelope {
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
                let motor_position_tolerance = paired
                    .each_ref()
                    .map(|motor| motors[motor].feedback_position_tolerance);
                dual_cranks.push(DualCrankEnvelope {
                    linkage: linkage.clone(),
                    motors: paired,
                    joints: [
                        JointEnvelope::from_description(description, &linkage.joints[0])?,
                        JointEnvelope::from_description(description, &linkage.joints[1])?,
                    ],
                    motor_position_tolerance,
                });
            }
        }
        Ok(Self {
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

    #[cfg(test)]
    pub(crate) fn validate_feedback_positions(
        &self,
        feedback: &HashMap<MotorName, Feedback>,
    ) -> Result<(), FeedbackViolation> {
        let now = Instant::now();
        self.track_feedback_positions(
            |motor| FeedbackHistory {
                latest: feedback.get(motor).map(|value| TimedFeedback {
                    value: *value,
                    published_velocity: value.velocity,
                    received: now,
                }),
                previous: Default::default(),
            },
            &mut DualCrankFeedbackState::default(),
            now,
            Duration::ZERO,
            Duration::ZERO,
        )
        .map(|_| ())
    }

    pub(crate) fn track_feedback_positions(
        &self,
        feedback: impl Fn(&MotorName) -> FeedbackHistory,
        dual_crank_state: &mut DualCrankFeedbackState,
        now: Instant,
        maximum_skew: Duration,
        timeout: Duration,
    ) -> Result<bool, FeedbackViolation> {
        let fresh =
            |sample: &TimedFeedback| now.saturating_duration_since(sample.received) <= timeout;
        self.validate_other_feedback(|motor| {
            feedback(motor)
                .latest
                .filter(|sample| !self.has_dual_cranks() || fresh(sample))
                .map(|sample| sample.value)
        })?;
        if !self.has_dual_cranks() {
            return Ok(true);
        }
        let first_check = *dual_crank_state.first_check.get_or_insert(now);
        dual_crank_state
            .validated
            .resize_with(self.dual_cranks.len(), || None);
        let mut all_paired = true;
        let since = dual_crank_state.since;
        for (envelope, previous) in self.dual_cranks.iter().zip(&mut dual_crank_state.validated) {
            let history = envelope.motors.each_ref().map(|motor| {
                feedback(motor).filter(|sample| {
                    fresh(sample) && since.is_none_or(|since| sample.received >= since)
                })
            });
            for (motor, samples) in envelope.motors.iter().zip(&history) {
                if samples.latest.is_none() {
                    return Err(FeedbackViolation::MissingDualCrankMotor {
                        linkage: envelope.linkage.name.clone(),
                        motor: motor.clone(),
                    });
                }
            }

            let pairs = paired_feedback(
                history,
                previous.as_ref().map(|pair| pair.newest),
                maximum_skew,
            );
            if pairs.is_empty()
                && now.saturating_duration_since(
                    previous.as_ref().map_or(first_check, |pair| pair.oldest),
                ) >= timeout
            {
                return Err(FeedbackViolation::UnpairedDualCrankFeedback {
                    linkage: envelope.linkage.name.clone(),
                });
            }
            for pair in pairs.into_iter().rev() {
                let solution = match previous.as_ref().map(|pair| pair.solution) {
                    Some(solution) if solution.motors == pair.position => solution,
                    prior => envelope.validate_feedback(pair.position, prior)?,
                };
                *previous = Some(ValidatedDualCrankFeedback {
                    oldest: pair.oldest,
                    newest: pair.newest,
                    solution,
                });
            }
            all_paired &= previous.is_some();
        }
        Ok(all_paired)
    }

    pub(crate) fn has_dual_cranks(&self) -> bool {
        !self.dual_cranks.is_empty()
    }

    pub(crate) fn is_dual_crank_motor(&self, motor: &MotorName) -> bool {
        self.dual_cranks
            .iter()
            .any(|ankle| ankle.motors.contains(motor))
    }

    fn validate_other_feedback(
        &self,
        feedback: impl Fn(&MotorName) -> Option<Feedback>,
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
            let [Some(first), Some(second)] = differential.motors.each_ref().map(&feedback) else {
                continue;
            };
            let joints = differential
                .transmission
                .resolve_pair([first, second].map(|sample| CoordinateState {
                    position: sample.position,
                    velocity: sample.velocity,
                }));
            for ((state, joint), tolerance) in joints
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
        Ok(())
    }
}

impl DualCrankEnvelope {
    fn validate_feedback(
        &self,
        position: [f64; 2],
        previous: Option<DualCrankSolution>,
    ) -> Result<DualCrankSolution, FeedbackViolation> {
        let solved = self
            .linkage
            .solve(position, previous.map(|solved| solved.pose))
            .map_err(|error| {
                FeedbackViolation::UnsafePosition(format!(
                    "dual-crank {:?} feedback: {error}",
                    self.linkage.name
                ))
            })?;
        let tolerance = solved.joint_position_tolerance(self.motor_position_tolerance);
        for ((joint, position), tolerance) in self
            .joints
            .iter()
            .zip([solved.pose.pitch, solved.pose.roll])
            .zip(tolerance)
        {
            if !((joint.lower - tolerance)..=(joint.upper + tolerance)).contains(&position) {
                return Err(FeedbackViolation::UnsafePosition(format!(
                    "dual-crank {:?} feedback resolves joint {:?} position {position:.4} outside URDF limit [{:.4}, {:.4}] (feedback tolerance {tolerance:.6})",
                    self.linkage.name, joint.name, joint.lower, joint.upper,
                )));
            }
        }
        Ok(solved)
    }
}

fn paired_feedback(
    history: [FeedbackHistory; 2],
    after: Option<Instant>,
    maximum_skew: Duration,
) -> Vec<ShaftPair> {
    let [mut first, mut second] = history.each_ref().map(|samples| {
        samples
            .latest
            .iter()
            .chain(&samples.previous)
            .copied()
            .take_while(|sample| after.is_none_or(|after| sample.received > after))
            .peekable()
    });
    let mut pairs = Vec::new();
    while let (Some(a), Some(b)) = (first.peek().copied(), second.peek().copied()) {
        let first_is_later = a.received >= b.received;
        let (later, earlier, earlier_sample) = if first_is_later {
            (&mut first, &mut second, b)
        } else {
            (&mut second, &mut first, a)
        };
        let mut mate = later.next().expect("peeked shaft feedback");
        let skew = |received: Instant| {
            received.max(earlier_sample.received) - received.min(earlier_sample.received)
        };
        if skew(mate.received) > maximum_skew {
            continue;
        }
        // Robstride has no device timestamp. Match the older report to the
        // closest receive time, then leave only earlier observations to pair.
        while later
            .peek()
            .is_some_and(|sample| skew(sample.received) < skew(mate.received))
        {
            mate = later.next().expect("peeked shaft feedback");
        }
        earlier.next();
        let oldest = mate.received.min(earlier_sample.received);
        let newest = mate.received.max(earlier_sample.received);
        let position = if first_is_later {
            [mate.value.position, earlier_sample.value.position]
        } else {
            [earlier_sample.value.position, mate.value.position]
        };
        pairs.push(ShaftPair {
            oldest,
            newest,
            position,
        });
        for shaft in [later, earlier] {
            while shaft.peek().is_some_and(|sample| sample.received >= oldest) {
                shaft.next();
            }
        }
    }
    pairs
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
    use std::path::Path;

    use super::*;
    use crate::config::ResolvedTopology;

    // Left ankle at 14.9 degrees of roll and at 0 and 1 degree of pitch.
    const FIRST_POSE: [f64; 2] = [0.32577357774667615, 0.3244170131547137];
    const SECOND_POSE: [f64; 2] = [0.30735360524774347, 0.34283049218313266];
    const OVERTRAVEL: [f64; 2] = [0.4406771354, 0.4361267397];

    struct AnkleFeedback {
        envelope: MechanicalEnvelope,
        state: DualCrankFeedbackState,
        motors: [MotorName; 2],
        start: Instant,
    }

    impl AnkleFeedback {
        fn new() -> Self {
            let root = Path::new(env!("CARGO_MANIFEST_DIR"));
            let topology = ResolvedTopology::load(root.join("config/bello-mini-sim.yaml")).unwrap();
            let group = topology
                .groups()
                .find(|(name, _)| name.as_str() == "lower_body")
                .unwrap()
                .1;
            let mut envelope = group.mechanical.clone();
            envelope
                .dual_cranks
                .retain(|ankle| ankle.motors[0].as_str() == "left_ankle_motor_1");
            assert_eq!(envelope.dual_cranks.len(), 1);
            Self {
                motors: envelope.dual_cranks[0].motors.clone(),
                envelope,
                state: DualCrankFeedbackState::default(),
                start: Instant::now(),
            }
        }

        fn check(
            &mut self,
            now_us: u64,
            latest: [Option<(u64, f64)>; 2],
            previous: [Option<(u64, f64)>; 2],
        ) -> Result<bool, FeedbackViolation> {
            self.check_history(now_us, latest, previous.each_ref().map(Option::as_slice))
        }

        fn check_history(
            &mut self,
            now_us: u64,
            latest: [Option<(u64, f64)>; 2],
            previous: [&[(u64, f64)]; 2],
        ) -> Result<bool, FeedbackViolation> {
            let sample = |(us, position)| TimedFeedback {
                received: self.start + Duration::from_micros(us),
                published_velocity: 0.0,
                value: Feedback {
                    position,
                    ..Feedback::default()
                },
            };
            self.envelope.track_feedback_positions(
                |motor| {
                    let index = self.motors.iter().position(|name| name == motor).unwrap();
                    FeedbackHistory {
                        latest: latest[index].map(sample),
                        previous: previous[index].iter().copied().map(sample).collect(),
                    }
                },
                &mut self.state,
                self.start + Duration::from_micros(now_us),
                Duration::from_micros(1667),
                Duration::from_millis(100),
            )
        }
    }

    #[test]
    fn dual_crank_does_not_reuse_a_shaft_sample_when_its_mate_moves() {
        let mut ankle = AnkleFeedback::new();
        let first = [Some((0, FIRST_POSE[0])), Some((100, FIRST_POSE[1]))];
        assert!(ankle.check(100, first, [None; 2]).unwrap());

        for now in [500, 4_000, 8_000] {
            let mixed = [first[0], Some((now, SECOND_POSE[1]))];
            assert!(ankle.check(now, mixed, [None; 2]).unwrap());
        }
        let second = [
            Some((12_000, SECOND_POSE[0])),
            Some((12_100, SECOND_POSE[1])),
        ];
        assert!(ankle.check(12_100, second, first).unwrap());
        let skewed = [
            Some((98_000, SECOND_POSE[0])),
            Some((102_000, SECOND_POSE[1])),
        ];
        assert!(ankle.check(102_000, skewed, [None; 2]).unwrap());

        let unsafe_pair = [
            Some((103_000, OVERTRAVEL[0])),
            Some((103_100, OVERTRAVEL[1])),
        ];
        assert!(matches!(
            ankle.check(103_100, unsafe_pair, second),
            Err(FeedbackViolation::UnsafePosition(_))
        ));
    }

    #[test]
    fn dual_crank_startup_uses_the_complete_burst_when_only_one_shaft_has_advanced() {
        let mut ankle = AnkleFeedback::new();
        let latest = [Some((2500, FIRST_POSE[0])), Some((3500, SECOND_POSE[1]))];
        assert!(
            ankle
                .check(3500, latest, [None, Some((2600, FIRST_POSE[1]))])
                .unwrap()
        );
        let mixed = [FIRST_POSE[0], SECOND_POSE[1]];
        let latest = [Some((4000, mixed[0])), Some((4050, mixed[1]))];
        assert!(matches!(
            ankle.check(4050, latest, [None; 2]),
            Err(FeedbackViolation::UnsafePosition(_))
        ));
    }

    #[test]
    fn dual_crank_checks_both_completed_bursts_for_overtravel() {
        let mut ankle = AnkleFeedback::new();
        for (earlier, later) in [(FIRST_POSE, OVERTRAVEL), (OVERTRAVEL, FIRST_POSE)] {
            ankle.state.reset();
            let previous = [Some((1000, earlier[0])), Some((1010, earlier[1]))];
            let latest = [Some((4300, later[0])), Some((4400, later[1]))];
            assert!(matches!(
                ankle.check(4400, latest, previous),
                Err(FeedbackViolation::UnsafePosition(_))
            ));
        }
    }

    #[test]
    fn dual_crank_keeps_an_older_pair_when_newer_samples_are_unpaired() {
        let mut ankle = AnkleFeedback::new();
        let latest = [Some((10000, SECOND_POSE[0])), Some((5000, SECOND_POSE[1]))];
        let previous = [Some((1000, FIRST_POSE[0])), Some((1200, FIRST_POSE[1]))];
        assert!(ankle.check(10000, latest, previous).unwrap());
    }

    #[test]
    fn dual_crank_pairs_100_hz_and_1_khz_feedback_seen_on_a_5_ms_poll() {
        let mut ankle = AnkleFeedback::new();
        for cycle in 0..=12 {
            let burst = cycle * 10_000;
            let pose = [FIRST_POSE, SECOND_POSE][cycle as usize % 2];
            let latest = [Some((burst + 100, pose[0])), Some((burst + 5000, pose[1]))];
            let fast_history =
                std::array::from_fn::<_, 5, _>(|i| (burst + (4000 - 1000 * i as u64), pose[1]));
            assert!(
                ankle
                    .check_history(burst + 5100, latest, [&[], &fast_history])
                    .unwrap()
            );
        }
    }

    #[test]
    fn dual_crank_recovery_requires_both_samples_from_after_stop() {
        let mut ankle = AnkleFeedback::new();
        ankle.state = DualCrankFeedbackState::since(ankle.start + Duration::from_micros(1000));
        let previous = [Some((900, FIRST_POSE[0])), Some((950, FIRST_POSE[1]))];
        let latest = [Some((900, FIRST_POSE[0])), Some((1050, SECOND_POSE[1]))];
        assert!(matches!(
            ankle.check(1050, latest, previous),
            Err(FeedbackViolation::MissingDualCrankMotor { .. })
        ));
        let latest = [Some((1100, SECOND_POSE[0])), latest[1]];
        assert!(ankle.check(1100, latest, previous).unwrap());
    }

    #[test]
    fn dual_crank_feedback_times_out_when_both_motors_report_without_a_pair() {
        let mut ankle = AnkleFeedback::new();
        let first = [Some((0, FIRST_POSE[0])), Some((100, FIRST_POSE[1]))];
        assert!(ankle.check(100, first, [None; 2]).unwrap());
        let readings = |now| {
            [
                Some((now - 4000, FIRST_POSE[0])),
                Some((now, FIRST_POSE[1])),
            ]
        };
        for now in [20_000, 40_000, 60_000, 80_000] {
            assert!(
                ankle
                    .check(now, readings(now), readings(now - 10_000))
                    .unwrap()
            );
        }
        assert!(matches!(
            ankle.check(100_000, readings(100_000), readings(90_000)),
            Err(FeedbackViolation::UnpairedDualCrankFeedback { .. })
        ));
        ankle.state.reset();
        assert!(
            !ankle
                .check(100_000, readings(100_000), readings(90_000))
                .unwrap()
        );
        assert!(matches!(
            ankle.check(110_000, [None, Some((110_000, FIRST_POSE[1]))], [None; 2]),
            Err(FeedbackViolation::MissingDualCrankMotor { .. })
        ));
    }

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

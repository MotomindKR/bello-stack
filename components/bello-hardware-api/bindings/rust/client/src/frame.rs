use std::collections::BTreeMap;

use bello_hardware_api::{JointCommand, MotorCommand, MotorGains as ProtoMotorGains};

use crate::inventory::{GroupDefinition, Motor};
use crate::{Error, MotorGroup};

/// One coordinate's hybrid impedance target, expressed in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoordinateTarget {
    position: f64,
    velocity: f64,
    torque_feedforward: f64,
    kp: f64,
    kd: f64,
}

impl CoordinateTarget {
    pub fn position(position_radians: f64, kp: f64, kd: f64) -> Self {
        Self::hybrid(position_radians, 0.0, 0.0, kp, kd)
    }

    /// Creates a pure feed-forward torque target with zero feedback gains.
    pub fn torque(torque_newton_metres: f64) -> Self {
        Self::hybrid(0.0, 0.0, torque_newton_metres, 0.0, 0.0)
    }

    /// Creates zero-velocity damping with no position stiffness.
    pub fn damping(kd: f64) -> Self {
        Self::hybrid(0.0, 0.0, 0.0, 0.0, kd)
    }

    pub fn hybrid(
        position_radians: f64,
        velocity_radians_per_second: f64,
        torque_feedforward_newton_metres: f64,
        kp: f64,
        kd: f64,
    ) -> Self {
        Self {
            position: position_radians,
            velocity: velocity_radians_per_second,
            torque_feedforward: torque_feedforward_newton_metres,
            kp,
            kd,
        }
    }

    pub fn velocity(mut self, velocity_radians_per_second: f64) -> Self {
        self.velocity = velocity_radians_per_second;
        self
    }

    pub fn torque_feedforward(mut self, torque_newton_metres: f64) -> Self {
        self.torque_feedforward = torque_newton_metres;
        self
    }

    fn validate(self, coordinate: &str) -> Result<Self, Error> {
        validate_finite(
            coordinate,
            [
                ("position", self.position),
                ("velocity", self.velocity),
                ("torque feed-forward", self.torque_feedforward),
                ("kp", self.kp),
                ("kd", self.kd),
            ],
        )?;
        if self.kp < 0.0 || self.kd < 0.0 {
            return Err(Error::InvalidTarget {
                coordinate: coordinate.into(),
                detail: "kp and kd must be non-negative".into(),
            });
        }
        Ok(self)
    }

    fn into_motor_command(self, motor: &Motor) -> MotorCommand {
        MotorCommand {
            motor_name: motor.name().into(),
            position: self.position,
            velocity: self.velocity,
            torque_feedforward: self.torque_feedforward,
            kp: self.kp,
            kd: self.kd,
        }
    }
}

/// A joint reference in radians, radians per second, and newton-metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointTarget {
    position: f64,
    velocity: f64,
    torque_feedforward: f64,
}

impl JointTarget {
    /// Creates a position reference with zero velocity and feed-forward torque.
    pub fn position(position_radians: f64) -> Self {
        Self {
            position: position_radians,
            velocity: 0.0,
            torque_feedforward: 0.0,
        }
    }

    pub fn velocity(mut self, velocity_radians_per_second: f64) -> Self {
        self.velocity = velocity_radians_per_second;
        self
    }

    pub fn torque_feedforward(mut self, torque_newton_metres: f64) -> Self {
        self.torque_feedforward = torque_newton_metres;
        self
    }

    fn into_command(self, name: &str) -> Result<JointCommand, Error> {
        validate_finite(
            name,
            [
                ("position", self.position),
                ("velocity", self.velocity),
                ("torque feed-forward", self.torque_feedforward),
            ],
        )?;
        Ok(JointCommand {
            joint_name: name.into(),
            position: self.position,
            velocity: self.velocity,
            torque_feedforward: self.torque_feedforward,
        })
    }
}

/// Position and velocity feedback gains for one physical motor shaft.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorGains {
    pub kp: f64,
    pub kd: f64,
}

impl MotorGains {
    pub fn new(kp: f64, kd: f64) -> Self {
        Self { kp, kd }
    }

    fn into_proto(self, motor: &str) -> Result<ProtoMotorGains, Error> {
        if !self.kp.is_finite() || !self.kd.is_finite() || self.kp < 0.0 || self.kd < 0.0 {
            return Err(Error::InvalidArgument(format!(
                "gains for motor {motor:?} must be finite and non-negative"
            )));
        }
        Ok(ProtoMotorGains {
            motor_name: motor.into(),
            kp: self.kp,
            kd: self.kd,
        })
    }
}

fn validate_finite<'a>(
    coordinate: &str,
    values: impl IntoIterator<Item = (&'a str, f64)>,
) -> Result<(), Error> {
    for (field, value) in values {
        if !value.is_finite() {
            return Err(Error::InvalidTarget {
                coordinate: coordinate.into(),
                detail: format!("{field} must be finite"),
            });
        }
    }
    Ok(())
}

#[derive(Clone, Debug, PartialEq)]
pub struct CommandFrame {
    group: String,
    commands: CommandTargets,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum CommandTargets {
    Motors(Vec<MotorCommand>),
    Joints {
        commands: Vec<JointCommand>,
        motor_gains: Vec<ProtoMotorGains>,
    },
}

impl CommandTargets {
    pub(crate) fn is_joint(&self) -> bool {
        matches!(self, Self::Joints { .. })
    }
}

impl CommandFrame {
    fn new(
        group: &GroupDefinition,
        targets: impl IntoIterator<Item = (impl AsRef<str>, CoordinateTarget)>,
    ) -> Result<Self, Error> {
        let commands = resolve_commands(
            &group.name,
            &group.coordinate_indices,
            group.motors.iter().map(Motor::coordinate),
            targets,
            |index, coordinate, target| {
                Ok(target
                    .validate(coordinate)?
                    .into_motor_command(&group.motors[index]))
            },
        )?;
        Ok(Self {
            group: group.name.clone(),
            commands: CommandTargets::Motors(commands),
        })
    }

    pub fn group(&self) -> &str {
        &self.group
    }

    pub fn len(&self) -> usize {
        match &self.commands {
            CommandTargets::Motors(commands) => commands.len(),
            CommandTargets::Joints { commands, .. } => commands.len(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    pub(crate) fn into_commands(self, expected_group: &str) -> Result<CommandTargets, Error> {
        if self.group != expected_group {
            return Err(Error::FrameGroupMismatch {
                expected: expected_group.into(),
                actual: self.group,
            });
        }
        Ok(self.commands)
    }
}

fn resolve_commands<'a, T, C>(
    group: &str,
    indices: &BTreeMap<String, usize>,
    expected_names: impl Iterator<Item = &'a str>,
    targets: impl IntoIterator<Item = (impl AsRef<str>, T)>,
    make_command: impl Fn(usize, &str, T) -> Result<C, Error>,
) -> Result<Vec<C>, Error> {
    let mut commands = Vec::with_capacity(indices.len());
    commands.resize_with(indices.len(), || None);
    for (coordinate, target) in targets {
        let coordinate = coordinate.as_ref();
        let Some(&index) = indices.get(coordinate) else {
            return Err(Error::UnknownCoordinate {
                group: group.into(),
                coordinate: coordinate.into(),
            });
        };
        if commands[index].is_some() {
            return Err(Error::DuplicateCoordinate {
                group: group.into(),
                coordinate: coordinate.into(),
            });
        }
        commands[index] = Some(make_command(index, coordinate, target)?);
    }
    let missing = expected_names
        .zip(&commands)
        .filter(|(_, command)| command.is_none())
        .map(|(name, _)| name.to_owned())
        .collect::<Vec<_>>();
    if !missing.is_empty() {
        return Err(Error::IncompleteFrame {
            group: group.into(),
            missing,
        });
    }
    Ok(commands.into_iter().flatten().collect())
}

impl MotorGroup {
    /// Creates a command frame from one target for each coordinate in the group.
    pub fn frame(
        &self,
        targets: impl IntoIterator<Item = (impl AsRef<str>, CoordinateTarget)>,
    ) -> Result<CommandFrame, Error> {
        CommandFrame::new(&self.definition, targets)
    }

    /// Creates a frame with one target per commandable joint and one gain pair per motor name.
    pub fn joint_frame(
        &self,
        targets: impl IntoIterator<Item = (impl AsRef<str>, JointTarget)>,
        motor_gains: impl IntoIterator<Item = (impl AsRef<str>, MotorGains)>,
    ) -> Result<CommandFrame, Error> {
        let joints = self.commandable_joints();
        if joints.is_empty() {
            return Err(Error::InvalidArgument(format!(
                "group {:?} does not support joint control",
                self.name()
            )));
        }
        let commands = resolve_commands(
            self.name(),
            &self.definition.joint_indices,
            joints.iter().map(String::as_str),
            targets,
            |_, joint, target| target.into_command(joint),
        )?;
        let motor_gains = resolve_commands(
            self.name(),
            &self.definition.motor_indices,
            self.motors().iter().map(Motor::name),
            motor_gains,
            |_, motor, gains| gains.into_proto(motor),
        )?;
        Ok(CommandFrame {
            group: self.name().into(),
            commands: CommandTargets::Joints {
                commands,
                motor_gains,
            },
        })
    }
}

#[cfg(test)]
mod tests {
    use std::{collections::BTreeMap, sync::Arc};

    use super::*;
    use crate::GroupState;
    use crate::inventory::MotorLimits;

    fn limits() -> MotorLimits {
        MotorLimits {
            position_min: -1.0,
            position_max: 1.0,
            velocity_min: -2.0,
            velocity_max: 2.0,
            torque_min: -3.0,
            torque_max: 3.0,
            kp_min: 0.0,
            kp_max: 100.0,
            kd_min: 0.0,
            kd_max: 10.0,
        }
    }

    fn group() -> GroupDefinition {
        let motors: Arc<[Motor]> = vec![
            Motor {
                name: "motor_a".into(),
                coordinate: "coordinate_a".into(),
                group: "pair".into(),
                bus: "can0".into(),
                id: 1,
                model: "test".into(),
                firmware_version: None,
                direction: 1,
                limits: limits(),
                initial_status: None,
            },
            Motor {
                name: "motor_b".into(),
                coordinate: "coordinate_b".into(),
                group: "pair".into(),
                bus: "can0".into(),
                id: 2,
                model: "test".into(),
                firmware_version: None,
                direction: 1,
                limits: limits(),
                initial_status: None,
            },
        ]
        .into();
        GroupDefinition {
            name: "pair".into(),
            control_rate_hz: 250.0,
            initial_state: crate::EnumValue::Known(GroupState::Idle),
            commandable_joints: Vec::new(),
            joint_indices: BTreeMap::new(),
            motor_indices: BTreeMap::new(),
            coordinate_indices: motors
                .iter()
                .enumerate()
                .map(|(index, motor)| (motor.coordinate().to_owned(), index))
                .collect::<BTreeMap<_, _>>(),
            motors,
        }
    }

    #[test]
    fn complete_frame_maps_coordinates_to_motor_commands() {
        let group = group();
        let frame = CommandFrame::new(
            &group,
            [
                ("coordinate_b", CoordinateTarget::torque(2.0)),
                ("coordinate_a", CoordinateTarget::position(1.0, 20.0, 1.0)),
            ],
        )
        .unwrap();
        let CommandTargets::Motors(commands) = frame.commands else {
            panic!("expected motor commands");
        };
        assert_eq!(commands[0].motor_name, "motor_a");
        assert_eq!(commands[0].position, 1.0);
        assert_eq!(commands[1].motor_name, "motor_b");
        assert_eq!(commands[1].torque_feedforward, 2.0);
    }

    #[test]
    fn incomplete_and_duplicate_frames_fail_locally() {
        let group = group();
        let target = CoordinateTarget::damping(1.0);
        let incomplete = CommandFrame::new(&group, [("coordinate_a", target)]);
        assert!(matches!(incomplete, Err(Error::IncompleteFrame { .. })));

        let duplicate =
            CommandFrame::new(&group, [("coordinate_a", target), ("coordinate_a", target)]);
        assert!(matches!(duplicate, Err(Error::DuplicateCoordinate { .. })));
    }
}

use bello_hardware_api::MotorTarget;

use crate::inventory::{GroupDefinition, Motor};
use crate::{Error, MotorGroup};

/// One coordinate's hybrid impedance target, expressed in SI units.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CoordinateTarget {
    /// Position target in radians.
    pub position: f64,
    /// Velocity target in radians per second.
    pub velocity: f64,
    /// Feed-forward torque in newton-metres.
    pub torque_feedforward: f64,
    /// Position gain in newton-metres per radian.
    pub kp: f64,
    /// Velocity gain in newton-metre-seconds per radian.
    pub kd: f64,
}

impl CoordinateTarget {
    fn into_command(self, motor: &Motor) -> Result<MotorTarget, Error> {
        let coordinate = motor.coordinate();
        for (field, value) in [
            ("position", self.position),
            ("velocity", self.velocity),
            ("torque feed-forward", self.torque_feedforward),
            ("kp", self.kp),
            ("kd", self.kd),
        ] {
            if !value.is_finite() {
                return Err(Error::InvalidTarget {
                    coordinate: coordinate.into(),
                    detail: format!("{field} must be finite"),
                });
            }
        }
        if self.kp < 0.0 || self.kd < 0.0 {
            return Err(Error::InvalidTarget {
                coordinate: coordinate.into(),
                detail: "kp and kd must be non-negative".into(),
            });
        }
        Ok(MotorTarget {
            position: self.position,
            velocity: self.velocity,
            torque_feedforward: self.torque_feedforward,
            kp: self.kp,
            kd: self.kd,
        })
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct CommandFrame {
    group: String,
    fingerprint: [u8; 32],
    commands: Vec<MotorTarget>,
}

impl CommandFrame {
    fn new(
        group: &GroupDefinition,
        targets: impl IntoIterator<Item = CoordinateTarget>,
    ) -> Result<Self, Error> {
        let mut targets = targets.into_iter();
        let mut commands = Vec::with_capacity(group.motors.len());
        for motor in group.motors.iter() {
            let target = targets.next().ok_or_else(|| {
                Error::InvalidArgument(format!(
                    "expected {} targets for group {:?}",
                    group.motors.len(),
                    group.name
                ))
            })?;
            commands.push(target.into_command(motor)?);
        }
        if targets.next().is_some() {
            return Err(Error::InvalidArgument(format!(
                "too many targets for group {:?}",
                group.name
            )));
        }
        Ok(Self {
            group: group.name.clone(),
            fingerprint: group.fingerprint,
            commands,
        })
    }

    pub fn group(&self) -> &str {
        &self.group
    }

    pub fn len(&self) -> usize {
        self.commands.len()
    }

    pub fn is_empty(&self) -> bool {
        self.commands.is_empty()
    }

    pub(crate) fn into_commands(self, group: &MotorGroup) -> Result<Vec<MotorTarget>, Error> {
        if self.group != group.name() {
            return Err(Error::FrameGroupMismatch {
                expected: group.name().into(),
                actual: self.group,
            });
        }
        if self.fingerprint != group.layout_fingerprint() {
            return Err(Error::InvalidArgument(
                "command frame was built for another layout".into(),
            ));
        }
        Ok(self.commands)
    }
}

impl MotorGroup {
    /// Creates a command frame from one target per slot in the group layout.
    pub fn frame(
        &self,
        targets: impl IntoIterator<Item = CoordinateTarget>,
    ) -> Result<CommandFrame, Error> {
        CommandFrame::new(&self.definition, targets)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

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
            id: 1,
            name: "pair".into(),
            control_rate_hz: 250.0,
            initial_state: crate::EnumValue::Known(GroupState::Idle),
            fingerprint: [0; 32],
            motors,
        }
    }

    #[test]
    fn complete_frame_maps_coordinates_to_motor_commands() {
        let group = group();
        let frame = CommandFrame::new(
            &group,
            [
                CoordinateTarget {
                    position: 1.0,
                    kp: 20.0,
                    kd: 1.0,
                    ..Default::default()
                },
                CoordinateTarget {
                    torque_feedforward: 2.0,
                    ..Default::default()
                },
            ],
        )
        .unwrap();
        assert_eq!(frame.commands[0].position, 1.0);
        assert_eq!(frame.commands[1].torque_feedforward, 2.0);
    }

    #[test]
    fn wrong_target_counts_fail_locally() {
        let group = group();
        let target = CoordinateTarget {
            kd: 1.0,
            ..Default::default()
        };
        assert!(CommandFrame::new(&group, [target]).is_err());
        assert!(CommandFrame::new(&group, [target; 3]).is_err());
    }

    #[test]
    fn rejects_nonfinite_values_and_negative_gains() {
        let group = group();
        for invalid in [
            CoordinateTarget {
                torque_feedforward: f64::INFINITY,
                ..Default::default()
            },
            CoordinateTarget {
                kp: -1.0,
                ..Default::default()
            },
            CoordinateTarget {
                kd: -1.0,
                ..Default::default()
            },
        ] {
            assert!(matches!(
                CommandFrame::new(&group, [invalid, CoordinateTarget::default()]),
                Err(Error::InvalidTarget { .. })
            ));
        }
    }
}

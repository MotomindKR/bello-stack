use crate::config::{CommandBehavior, MotorCommandPolicy};
use crate::domain::{ImpedanceCommand, SafetyViolation};
use crate::hardware::robstride::MotorSpec;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CommandPolicyCheck {
    CommandLimit,
    PositionStep,
}

impl CommandPolicyCheck {
    pub(crate) fn as_str(self) -> &'static str {
        match self {
            Self::CommandLimit => "command_limit",
            Self::PositionStep => "command_position_step",
        }
    }
}

#[derive(Clone, Debug)]
pub(crate) struct CommandPolicyIssue {
    pub(crate) check: CommandPolicyCheck,
    pub(crate) behavior: CommandBehavior,
    pub(crate) violation: SafetyViolation,
    pub(crate) detail: String,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum PositionReference {
    Measured(f64),
    PreviousTarget(f64),
}

impl PositionReference {
    fn value(self) -> f64 {
        match self {
            Self::Measured(value) | Self::PreviousTarget(value) => value,
        }
    }

    fn description(self) -> &'static str {
        match self {
            Self::Measured(_) => "measured position",
            Self::PreviousTarget(_) => "previous accepted target",
        }
    }
}

pub(crate) fn select_position_reference(
    same_lease_generation: bool,
    previous_target: Option<f64>,
    measured_position: Option<f64>,
) -> Option<PositionReference> {
    if same_lease_generation {
        previous_target.map(PositionReference::PreviousTarget)
    } else {
        measured_position.map(PositionReference::Measured)
    }
}

pub(crate) fn coupled_limit_behavior<'a>(
    policies: impl IntoIterator<Item = &'a MotorCommandPolicy>,
) -> CommandBehavior {
    for policy in policies {
        if policy.limit == CommandBehavior::Fault {
            return CommandBehavior::Fault;
        }
    }
    CommandBehavior::Reject
}

pub(crate) fn check_command(
    command: ImpedanceCommand,
    position_reference: Option<PositionReference>,
    motor: &MotorSpec,
) -> Option<CommandPolicyIssue> {
    for (label, value) in [
        ("position", command.position),
        ("velocity", command.velocity),
        ("torque", command.torque),
        ("kp", command.kp),
        ("kd", command.kd),
    ] {
        if !value.is_finite() {
            return Some(CommandPolicyIssue {
                check: CommandPolicyCheck::CommandLimit,
                behavior: CommandBehavior::Fault,
                violation: SafetyViolation::NonFinite { field: label },
                detail: format!("{label} command is not finite"),
            });
        }
    }
    let limits = [
        (
            SafetyViolation::PositionLimit,
            command.position,
            motor.limits.position_min,
            motor.limits.position_max,
        ),
        (
            SafetyViolation::VelocityLimit,
            command.velocity,
            motor.limits.velocity_min,
            motor.limits.velocity_max,
        ),
    ];
    for (violation, value, minimum, maximum) in limits {
        if let Some(issue) = limit_issue(violation, value, minimum, maximum, motor) {
            return Some(issue);
        }
    }
    if let Some(issue) = check_torque(command.torque, motor) {
        return Some(issue);
    }

    if let Some(reference) = position_reference {
        let reference_position = reference.value();
        let delta = command.position - reference_position;
        if delta.abs() > motor.command_policy.maximum_position_step {
            let behavior = motor.command_policy.position_step;
            return Some(CommandPolicyIssue {
                check: CommandPolicyCheck::PositionStep,
                behavior,
                violation: SafetyViolation::PositionStep,
                detail: format!(
                    "position target step {delta} from {} {reference_position} exceeds {}",
                    reference.description(),
                    motor.command_policy.maximum_position_step
                ),
            });
        }
    }

    None
}

pub(crate) fn check_torque(value: f64, motor: &MotorSpec) -> Option<CommandPolicyIssue> {
    limit_issue(
        SafetyViolation::TorqueLimit,
        value,
        motor.limits.torque_min,
        motor.limits.torque_max,
        motor,
    )
}

fn limit_issue(
    violation: SafetyViolation,
    value: f64,
    minimum: f64,
    maximum: f64,
    motor: &MotorSpec,
) -> Option<CommandPolicyIssue> {
    (!(minimum..=maximum).contains(&value)).then(|| CommandPolicyIssue {
        check: CommandPolicyCheck::CommandLimit,
        behavior: motor.command_policy.limit,
        violation,
        detail: format!("command value {value} outside [{minimum}, {maximum}]"),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::MotorConfig;

    fn motor() -> MotorSpec {
        let config: MotorConfig = serde_yaml::from_str(
            r#"
name: motor
coordinate: joint
bus: can
id: 1
model: RS_03
command_policy: { limit: reject }
"#,
        )
        .unwrap();
        MotorSpec::try_from(&config).unwrap()
    }

    #[test]
    fn position_limit_rejects() {
        let motor = motor();
        let report = check_command(
            ImpedanceCommand {
                position: motor.limits.position_max + 1.0,
                ..Default::default()
            },
            None,
            &motor,
        )
        .unwrap();
        assert_eq!(report.violation, SafetyViolation::PositionLimit);
        assert_eq!(report.behavior, CommandBehavior::Reject);
    }

    #[test]
    fn feedforward_torque_limit_rejects() {
        let motor = motor();
        let report = check_command(
            ImpedanceCommand {
                torque: motor.limits.torque_max + 1.0,
                ..Default::default()
            },
            None,
            &motor,
        )
        .unwrap();
        assert_eq!(report.violation, SafetyViolation::TorqueLimit);
        assert_eq!(report.behavior, CommandBehavior::Reject);
    }

    #[test]
    fn non_finite_gains_fault_even_with_other_limit_violations() {
        let motor = motor();
        let report = check_command(
            ImpedanceCommand {
                position: motor.limits.position_max + 1.0,
                kp: f64::NAN,
                ..Default::default()
            },
            None,
            &motor,
        )
        .unwrap();
        assert_eq!(report.violation, SafetyViolation::NonFinite { field: "kp" });
        assert_eq!(report.behavior, CommandBehavior::Fault);
    }

    #[test]
    fn coupled_limit_faults_if_any_affected_motor_requests_fault() {
        let first = MotorCommandPolicy::default();
        let mut second = first.clone();
        assert_eq!(
            coupled_limit_behavior([&first, &second]),
            CommandBehavior::Reject
        );

        second.limit = CommandBehavior::Fault;
        assert_eq!(
            coupled_limit_behavior([&first, &second]),
            CommandBehavior::Fault
        );
    }

    #[test]
    fn finite_gains_are_not_limited() {
        let motor = motor();
        let command = ImpedanceCommand {
            kp: motor.limits.kp_max * 2.0,
            kd: motor.limits.kd_max * 2.0,
            ..Default::default()
        };
        let report = check_command(command, None, &motor);
        assert!(report.is_none());
    }

    #[test]
    fn position_step_reports_its_reference() {
        let mut motor = motor();
        motor.command_policy.maximum_position_step = 0.5;
        let report = check_command(
            ImpedanceCommand {
                position: 1.0,
                ..Default::default()
            },
            Some(PositionReference::Measured(0.0)),
            &motor,
        )
        .unwrap();
        assert_eq!(report.check, CommandPolicyCheck::PositionStep);
        assert!(report.detail.contains("measured position"));

        let report = check_command(
            ImpedanceCommand {
                position: 1.0,
                ..Default::default()
            },
            Some(PositionReference::PreviousTarget(0.25)),
            &motor,
        )
        .unwrap();
        assert_eq!(report.check, CommandPolicyCheck::PositionStep);
        assert!(report.detail.contains("previous accepted target"));
    }

    #[test]
    fn target_step_rejects_only_above_the_configured_limit() {
        let mut motor = motor();
        motor.command_policy.maximum_position_step = 0.75;
        motor.command_policy.position_step = CommandBehavior::Reject;
        let command = ImpedanceCommand::default();
        let at_limit = check_command(command, Some(PositionReference::Measured(-0.75)), &motor);
        assert!(at_limit.is_none());

        let report =
            check_command(command, Some(PositionReference::Measured(-0.76)), &motor).unwrap();
        assert_eq!(report.check, CommandPolicyCheck::PositionStep);
        assert_eq!(report.behavior, CommandBehavior::Reject);
    }

    #[test]
    fn first_target_uses_feedback_then_later_targets_use_the_last_accepted_target() {
        assert_eq!(
            select_position_reference(false, Some(0.75), Some(0.1)),
            Some(PositionReference::Measured(0.1))
        );
        assert_eq!(
            select_position_reference(true, Some(0.75), Some(0.1)),
            Some(PositionReference::PreviousTarget(0.75))
        );
    }
}

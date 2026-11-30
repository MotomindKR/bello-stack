use std::collections::BTreeMap;
use std::time::Duration;

use crate::{TelemetryOptions, TelemetryStream};
use bello_hardware_api::WatchTelemetryResponse;
use bello_hardware_api::watch_telemetry_response::Payload;
pub use bello_hardware_api::{Quaternion, Vector3};

use crate::inventory::DeviceStatus;
use crate::{
    CommandBehavior, CommandPolicyCheck, EnumValue, Error, FaultResponse, GroupCause, GroupState,
    Robot,
};

#[derive(Clone, Debug, PartialEq)]
pub struct MotorSnapshot {
    pub monotonic_ns: u64,
    pub group: String,
    pub motor: String,
    pub coordinate: String,
    pub position: f64,
    pub velocity: f64,
    pub torque: f64,
    pub temperature: f64,
    pub fault_bits: u32,
    pub mode_status: u32,
    pub feedback_age: Duration,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ImuSnapshot {
    pub monotonic_ns: u64,
    pub imu: String,
    pub orientation: Quaternion,
    pub angular_velocity: Vector3,
    pub linear_acceleration: Vector3,
    pub device_timestamp: Duration,
    pub sample_age: Duration,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct GroupSnapshot {
    pub monotonic_ns: u64,
    pub group: String,
    pub state: EnumValue<GroupState>,
    pub detail: String,
    pub cause: EnumValue<GroupCause>,
    pub command_count: u64,
    pub control_tick: u64,
    pub jitter_us: i64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HealthSnapshot {
    pub monotonic_ns: u64,
    pub component: String,
    pub status: Option<DeviceStatus>,
    pub dropped_events: u64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CommandPolicySnapshot {
    pub monotonic_ns: u64,
    pub group: String,
    pub motor: String,
    pub check: EnumValue<CommandPolicyCheck>,
    pub behavior: EnumValue<CommandBehavior>,
    pub detail: String,
    pub command_modified: bool,
    pub command_rejected: bool,
    pub fault_response: EnumValue<FaultResponse>,
}

/// One telemetry update or a boundary between subscriptions.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum TelemetryEvent {
    /// The subscription restarted. Events between subscriptions cannot be replayed.
    Reconnected,
    Motor(MotorSnapshot),
    Imu(ImuSnapshot),
    PowerBoard(crate::PowerBoardSnapshot),
    Group(GroupSnapshot),
    Health(HealthSnapshot),
    CommandPolicy(CommandPolicySnapshot),
}

pub use TelemetryEvent as RobotStateChange;

/// Latest-value aggregate built from the event-based telemetry stream.
#[derive(Clone, Debug)]
pub struct RobotState {
    robot: Robot,
    generation: u64,
    monotonic_ns: u64,
    motors: BTreeMap<String, MotorSnapshot>,
    groups: BTreeMap<String, GroupSnapshot>,
    imus: BTreeMap<String, ImuSnapshot>,
    power_boards: BTreeMap<String, crate::PowerBoardSnapshot>,
    health: BTreeMap<String, HealthSnapshot>,
    command_policies: BTreeMap<(String, Option<CommandPolicyCheck>), CommandPolicySnapshot>,
    last_change: Option<RobotStateChange>,
}

impl RobotState {
    fn new(robot: Robot) -> Self {
        Self {
            robot,
            generation: 0,
            monotonic_ns: 0,
            motors: BTreeMap::new(),
            groups: BTreeMap::new(),
            imus: BTreeMap::new(),
            power_boards: BTreeMap::new(),
            health: BTreeMap::new(),
            command_policies: BTreeMap::new(),
            last_change: None,
        }
    }

    pub fn generation(&self) -> u64 {
        self.generation
    }

    pub fn monotonic_ns(&self) -> u64 {
        self.monotonic_ns
    }

    /// Returns the exact entry updated by the most recent successful `changed` call.
    pub fn last_change(&self) -> Option<&RobotStateChange> {
        self.last_change.as_ref()
    }

    pub fn motor(&self, name: impl AsRef<str>) -> Result<&MotorSnapshot, Error> {
        let name = name.as_ref();
        if !self.robot.inventory.motors.contains_key(name) {
            return Err(Error::StateUnavailable {
                kind: "motor",
                name: name.into(),
            });
        }
        self.motors
            .get(name)
            .ok_or_else(|| Error::StateUnavailable {
                kind: "motor",
                name: name.into(),
            })
    }

    pub fn coordinate(&self, name: impl AsRef<str>) -> Result<&MotorSnapshot, Error> {
        let name = name.as_ref();
        let motor =
            self.robot
                .inventory
                .coordinates
                .get(name)
                .ok_or_else(|| Error::StateUnavailable {
                    kind: "coordinate",
                    name: name.into(),
                })?;
        self.motors
            .get(motor)
            .ok_or_else(|| Error::StateUnavailable {
                kind: "coordinate",
                name: name.into(),
            })
    }

    pub fn group(&self, name: impl AsRef<str>) -> Result<&GroupSnapshot, Error> {
        let name = name.as_ref();
        self.groups
            .get(name)
            .ok_or_else(|| Error::StateUnavailable {
                kind: "motor group",
                name: name.into(),
            })
    }

    pub fn imu(&self, name: impl AsRef<str>) -> Result<&ImuSnapshot, Error> {
        let name = name.as_ref();
        self.imus.get(name).ok_or_else(|| Error::StateUnavailable {
            kind: "IMU",
            name: name.into(),
        })
    }

    pub fn health(&self, component: impl AsRef<str>) -> Option<&HealthSnapshot> {
        self.health.get(component.as_ref())
    }

    /// Returns the latest health event for every component in stable name order.
    pub fn health_snapshots(&self) -> impl Iterator<Item = &HealthSnapshot> {
        self.health.values()
    }

    /// Returns the latest event for each observed motor/policy-check pair.
    ///
    /// Repeated events replace the previous value for the same pair. Future
    /// unknown check values share one slot per motor, keeping the aggregate
    /// bounded by the configured motors and known policy-check classes.
    pub fn command_policies(&self) -> impl Iterator<Item = &CommandPolicySnapshot> {
        self.command_policies.values()
    }

    pub fn motors(&self) -> impl Iterator<Item = &MotorSnapshot> {
        self.motors.values()
    }

    pub fn groups(&self) -> impl Iterator<Item = &GroupSnapshot> {
        self.groups.values()
    }

    pub fn imus(&self) -> impl Iterator<Item = &ImuSnapshot> {
        self.imus.values()
    }

    pub fn power_boards(&self) -> impl Iterator<Item = &crate::PowerBoardSnapshot> {
        self.power_boards.values()
    }

    fn clear_after_reconnect(&mut self) {
        self.power_boards.clear();
        self.generation = self.generation.saturating_add(1);
        self.monotonic_ns = 0;
        self.motors.clear();
        self.groups.clear();
        self.imus.clear();
        self.health.clear();
        self.command_policies.clear();
        self.last_change = None;
    }

    fn apply(&mut self, event: TelemetryEvent) {
        self.monotonic_ns = match &event {
            TelemetryEvent::Motor(v) => {
                self.motors.insert(v.motor.clone(), v.clone());
                v.monotonic_ns
            }
            TelemetryEvent::Imu(v) => {
                self.imus.insert(v.imu.clone(), v.clone());
                v.monotonic_ns
            }
            TelemetryEvent::Group(v) => {
                self.groups.insert(v.group.clone(), v.clone());
                v.monotonic_ns
            }
            TelemetryEvent::Health(v) => {
                self.health.insert(v.component.clone(), v.clone());
                v.monotonic_ns
            }
            TelemetryEvent::PowerBoard(v) => {
                self.power_boards.insert(v.board.clone(), v.clone());
                v.monotonic_ns
            }
            TelemetryEvent::CommandPolicy(v) => {
                self.command_policies
                    .insert((v.motor.clone(), v.check.known()), v.clone());
                v.monotonic_ns
            }
            TelemetryEvent::Reconnected => {
                self.clear_after_reconnect();
                return;
            }
        };
        self.last_change = Some(event);
    }
}

impl TelemetryEvent {
    pub(crate) fn decode(robot: &Robot, event: WatchTelemetryResponse) -> Result<Self, Error> {
        let payload = event
            .payload
            .ok_or_else(|| Error::Protocol("telemetry response has no payload".into()))?;
        Ok(match payload {
            Payload::PowerBoard(value) => {
                let board = robot
                    .inventory
                    .power_boards
                    .get(&value.board_name)
                    .ok_or_else(|| Error::Protocol("unknown power board".into()))?;
                Self::PowerBoard(crate::PowerBoardSnapshot::decode(
                    value,
                    board,
                    event.monotonic_ns,
                )?)
            }
            Payload::Motor(motor) => {
                let configured =
                    robot
                        .inventory
                        .motors
                        .get(&motor.motor_name)
                        .ok_or_else(|| {
                            Error::Protocol(format!(
                                "telemetry references unknown motor {:?}",
                                motor.motor_name
                            ))
                        })?;
                if configured.group() != motor.group {
                    return Err(Error::Protocol(format!(
                        "motor {:?} telemetry names group {:?}, expected {:?}",
                        motor.motor_name,
                        motor.group,
                        configured.group()
                    )));
                }
                Self::Motor(MotorSnapshot {
                    monotonic_ns: event.monotonic_ns,
                    group: motor.group,
                    motor: motor.motor_name,
                    coordinate: configured.coordinate().into(),
                    position: motor.position,
                    velocity: motor.velocity,
                    torque: motor.torque,
                    temperature: motor.temperature,
                    fault_bits: motor.fault_bits,
                    mode_status: motor.mode_status,
                    feedback_age: Duration::from_millis(motor.feedback_age_ms),
                })
            }
            Payload::Imu(imu) => {
                if !robot.inventory.imus.contains_key(&imu.imu_name) {
                    return Err(Error::Protocol(format!(
                        "telemetry references unknown IMU {:?}",
                        imu.imu_name
                    )));
                }
                let orientation = imu.orientation.ok_or_else(|| {
                    Error::Protocol(format!("IMU {:?} has no orientation", imu.imu_name))
                })?;
                let angular_velocity = imu.angular_velocity.ok_or_else(|| {
                    Error::Protocol(format!("IMU {:?} has no angular velocity", imu.imu_name))
                })?;
                let linear_acceleration = imu.linear_acceleration.ok_or_else(|| {
                    Error::Protocol(format!("IMU {:?} has no linear acceleration", imu.imu_name))
                })?;
                Self::Imu(ImuSnapshot {
                    monotonic_ns: event.monotonic_ns,
                    imu: imu.imu_name,
                    orientation,
                    angular_velocity,
                    linear_acceleration,
                    device_timestamp: Duration::from_millis(imu.device_timestamp_ms),
                    sample_age: Duration::from_millis(imu.sample_age_ms),
                })
            }
            Payload::Group(group) => {
                if !robot.inventory.groups.contains_key(&group.group) {
                    return Err(Error::Protocol(format!(
                        "telemetry references unknown motor group {:?}",
                        group.group
                    )));
                }
                Self::Group(GroupSnapshot {
                    monotonic_ns: event.monotonic_ns,
                    group: group.group,
                    state: EnumValue::from_raw(group.state),
                    detail: group.detail,
                    cause: EnumValue::from_raw(group.cause),
                    command_count: group.command_count,
                    control_tick: group.control_tick,
                    jitter_us: group.jitter_us,
                })
            }
            Payload::Health(health) => Self::Health(HealthSnapshot {
                monotonic_ns: event.monotonic_ns,
                component: health.component,
                status: health.device_status.map(Into::into),
                dropped_events: health.dropped_events,
            }),
            Payload::CommandPolicy(policy) => {
                let configured =
                    robot
                        .inventory
                        .motors
                        .get(&policy.motor_name)
                        .ok_or_else(|| {
                            Error::Protocol(format!(
                                "command-policy telemetry references unknown motor {:?}",
                                policy.motor_name
                            ))
                        })?;
                if configured.group() != policy.group {
                    return Err(Error::Protocol(format!(
                        "motor {:?} command-policy telemetry names group {:?}, expected {:?}",
                        policy.motor_name,
                        policy.group,
                        configured.group()
                    )));
                }
                let check = EnumValue::from_raw(policy.check);
                Self::CommandPolicy(CommandPolicySnapshot {
                    monotonic_ns: event.monotonic_ns,
                    group: policy.group,
                    motor: policy.motor_name,
                    check,
                    behavior: EnumValue::from_raw(policy.behavior),
                    detail: policy.detail,
                    command_modified: policy.command_modified,
                    command_rejected: policy.command_rejected,
                    fault_response: EnumValue::from_raw(policy.fault_response),
                })
            }
        })
    }
}

/// Read-only stream behavior. Motion sessions never use this reconnect policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StateStreamOptions {
    reconnect_on_unavailable: bool,
    reconnect_delay: Duration,
}

impl Default for StateStreamOptions {
    fn default() -> Self {
        Self {
            reconnect_on_unavailable: true,
            reconnect_delay: Duration::from_millis(200),
        }
    }
}

impl StateStreamOptions {
    pub fn reconnect_on_unavailable(mut self, enabled: bool) -> Self {
        self.reconnect_on_unavailable = enabled;
        self
    }

    pub fn reconnect_delay(mut self, delay: Duration) -> Self {
        self.reconnect_delay = delay;
        self
    }
}

/// Aggregates every telemetry event into a latest-value [`RobotState`].
pub struct RobotStates {
    telemetry: TelemetryStream,
    state: RobotState,
}

impl RobotStates {
    pub(crate) async fn open(robot: Robot, options: StateStreamOptions) -> Result<Self, Error> {
        let telemetry = TelemetryStream::open(
            &robot,
            TelemetryOptions {
                reconnect_on_unavailable: options.reconnect_on_unavailable,
                reconnect_delay: options.reconnect_delay,
                ..Default::default()
            },
            crate::error::is_unavailable,
        )
        .await?;
        Ok(Self {
            telemetry,
            state: RobotState::new(robot),
        })
    }

    pub fn latest(&self) -> &RobotState {
        &self.state
    }

    /// Applies the next event and returns the updated aggregate. Normal server EOF returns `None`.
    pub async fn changed(&mut self) -> Result<Option<&RobotState>, Error> {
        while let Some(event) = self.telemetry.next().await? {
            self.state.apply(event);
            if self.state.last_change.is_some() {
                return Ok(Some(&self.state));
            }
        }
        Ok(None)
    }
}

impl std::fmt::Debug for RobotStates {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter
            .debug_struct("RobotStates")
            .field("state", &self.state)
            .finish_non_exhaustive()
    }
}

use std::collections::BTreeSet;
use std::sync::Arc;
use std::time::{Duration, Instant};

use bello_hardware_api::{GetStateFrameRequest, GetStateFrameResponse};
use tonic::Code;

use crate::{EnumValue, Error, GroupCause, GroupState, MotorGroup, Quaternion, Robot, Vector3};

#[derive(Clone, Debug)]
pub struct StateFrameOptions {
    /// Motor groups from this robot connection. An empty list selects all configured groups.
    pub groups: Vec<MotorGroup>,
    /// `None` selects all configured IMUs. `Some(vec![])` excludes IMUs.
    pub imus: Option<Vec<String>>,
    /// Time to wait for a complete snapshot, including retry attempts.
    pub timeout: Duration,
}

impl Default for StateFrameOptions {
    fn default() -> Self {
        Self {
            groups: vec![],
            imus: None,
            timeout: Duration::from_secs(5),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct StateFrameMotor {
    pub sample_monotonic_ns: u64,
    pub sample_age_ns: u64,
    pub motor: String,
    pub coordinate: String,
    pub position: f64,
    pub velocity: f64,
    pub torque: f64,
    pub temperature: f64,
    pub fault_bits: u32,
    pub mode_status: u32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct StateFrameImu {
    pub sample_monotonic_ns: u64,
    pub sample_age_ns: u64,
    pub imu: String,
    pub orientation: Quaternion,
    pub angular_velocity: Vector3,
    pub linear_acceleration: Vector3,
    pub device_timestamp_ms: u64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct StateFrameGroup {
    pub sample_monotonic_ns: u64,
    pub sample_age_ns: u64,
    pub group: String,
    pub state: EnumValue<GroupState>,
    pub cause: EnumValue<GroupCause>,
    pub detail: String,
    pub command_count: u64,
    pub control_tick: u64,
    pub jitter_us: i64,
    /// Motor samples in the same slot order as `MotorGroup::motors()`.
    pub motors: Vec<StateFrameMotor>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct HardwareStateFrame {
    pub imus: Vec<StateFrameImu>,
    pub groups: Vec<StateFrameGroup>,
    /// Daemon monotonic clock when hardwared collected the samples.
    pub captured_monotonic_ns: u64,
    pub sample_span_ns: u64,
    pub oldest_sample_age_ns: u64,
    /// Local monotonic clock when the complete reply arrived.
    pub received_at: Instant,
    /// Full duration of the read, including any wait for the first complete frame.
    pub round_trip: Duration,
}

impl Robot {
    /// Read a complete snapshot of selected groups, their motors, and selected IMUs.
    pub async fn state_frame(
        &self,
        options: StateFrameOptions,
    ) -> Result<HardwareStateFrame, Error> {
        if options.timeout.is_zero() {
            return Err(Error::InvalidArgument(
                "state frame timeout must be positive".into(),
            ));
        }
        let started = Instant::now();
        let deadline = started
            .checked_add(options.timeout)
            .ok_or_else(|| Error::InvalidArgument("state frame timeout is too large".into()))?;
        let selection = GetStateFrameRequest {
            group_ids: options
                .groups
                .iter()
                .map(|group| {
                    let name = group.name();
                    if !Arc::ptr_eq(&self.reads, &group.robot.reads) {
                        return Err(Error::InvalidArgument(format!(
                            "group {name:?} belongs to another robot connection"
                        )));
                    }
                    let configured = self
                        .inventory
                        .groups
                        .get(name)
                        .ok_or_else(|| Error::UnknownGroup(name.into()))?;
                    if configured.fingerprint != group.layout_fingerprint() {
                        return Err(Error::InvalidArgument(format!(
                            "layout fingerprint changed for group {name:?}"
                        )));
                    }
                    Ok(configured.id)
                })
                .collect::<Result<_, _>>()?,
            exclude_imus: options.imus.as_ref().is_some_and(Vec::is_empty),
            imus: options.imus.unwrap_or_default(),
        };
        let mut client = self.reads.client.clone();
        let response = tokio::time::timeout_at(deadline.into(), async {
            loop {
                match client.get_state_frame(selection.clone()).await {
                    Ok(reply) => return Ok(reply.into_inner()),
                    Err(status) if status.code() == Code::FailedPrecondition => {
                        tokio::time::sleep(Duration::from_millis(10)).await;
                    }
                    Err(status) if status.code() == Code::DeadlineExceeded => {
                        return Err(Error::StateFrameTimeout);
                    }
                    Err(status) => return Err(status.into()),
                }
            }
        })
        .await
        .map_err(|_| Error::StateFrameTimeout)??;
        let received_at = Instant::now();
        self.decode_state_frame(&selection, response, received_at, received_at - started)
    }

    fn decode_state_frame(
        &self,
        selection: &GetStateFrameRequest,
        response: GetStateFrameResponse,
        received_at: Instant,
        round_trip: Duration,
    ) -> Result<HardwareStateFrame, Error> {
        let groups = if selection.group_ids.is_empty() {
            self.inventory.groups.values().map(|g| g.id).collect()
        } else {
            selection.group_ids.iter().copied().collect()
        };
        require_complete("group", &groups, response.groups.iter().map(|g| g.group_id))?;
        let imus = if selection.imus.is_empty() && !selection.exclude_imus {
            self.imus().map(|imu| imu.name.as_str()).collect()
        } else {
            selection.imus.iter().map(String::as_str).collect()
        };
        require_complete(
            "IMU",
            &imus,
            response.imus.iter().map(|imu| imu.imu_name.as_str()),
        )?;
        let mut group_states = Vec::with_capacity(response.groups.len());
        for group in response.groups {
            let configured = self.inventory.group_by_id(group.group_id)?;
            if group.layout_fingerprint != configured.fingerprint
                || group.motors.len() != configured.motors.len()
            {
                return Err(Error::Protocol(format!(
                    "state frame layout does not match group {:?}",
                    configured.name
                )));
            }
            let motors = group
                .motors
                .into_iter()
                .zip(configured.motors.iter())
                .map(|(motor, slot)| StateFrameMotor {
                    sample_monotonic_ns: motor.sample_monotonic_ns,
                    sample_age_ns: motor.sample_age_ns,
                    motor: slot.name().into(),
                    coordinate: slot.coordinate().into(),
                    position: motor.position,
                    velocity: motor.velocity,
                    torque: motor.torque,
                    temperature: motor.temperature,
                    fault_bits: motor.fault_bits,
                    mode_status: motor.mode_status,
                })
                .collect();
            group_states.push(StateFrameGroup {
                sample_monotonic_ns: group.sample_monotonic_ns,
                sample_age_ns: group.sample_age_ns,
                group: configured.name.clone(),
                state: EnumValue::from_raw(group.state),
                cause: EnumValue::from_raw(group.cause),
                detail: group.detail,
                command_count: group.command_count,
                control_tick: group.control_tick,
                jitter_us: group.jitter_us,
                motors,
            });
        }
        let imus = response
            .imus
            .into_iter()
            .map(|imu| {
                let (Some(orientation), Some(angular_velocity), Some(linear_acceleration)) = (
                    imu.orientation,
                    imu.angular_velocity,
                    imu.linear_acceleration,
                ) else {
                    return Err(Error::Protocol(format!(
                        "state frame IMU {:?} is incomplete",
                        imu.imu_name
                    )));
                };
                Ok(StateFrameImu {
                    sample_monotonic_ns: imu.sample_monotonic_ns,
                    sample_age_ns: imu.sample_age_ns,
                    imu: imu.imu_name,
                    orientation,
                    angular_velocity,
                    linear_acceleration,
                    device_timestamp_ms: imu.device_timestamp_ms,
                })
            })
            .collect::<Result<_, Error>>()?;
        Ok(HardwareStateFrame {
            imus,
            groups: group_states,
            captured_monotonic_ns: response.captured_monotonic_ns,
            oldest_sample_age_ns: response.oldest_sample_age_ns,
            sample_span_ns: response.sample_span_ns,
            received_at,
            round_trip,
        })
    }
}

fn require_complete<T: Ord + std::fmt::Debug>(
    kind: &str,
    expected: &BTreeSet<T>,
    names: impl ExactSizeIterator<Item = T>,
) -> Result<(), Error> {
    let count = names.len();
    let actual: BTreeSet<_> = names.collect();
    if actual.len() != count || &actual != expected {
        return Err(Error::Protocol(format!(
            "incomplete or duplicate {kind} entries in state frame: expected {expected:?}, received {actual:?}"
        )));
    }
    Ok(())
}

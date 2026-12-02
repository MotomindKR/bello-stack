use std::collections::BTreeSet;
use std::time::{Duration, Instant};

use bello_hardware_api::{GetStateFrameRequest, GetStateFrameResponse};
use tonic::Code;

use crate::{EnumValue, Error, GroupCause, GroupState, Quaternion, Robot, Vector3};

/// Empty selectors include all configured devices by default. The timeout covers all attempts.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StateFrameOptions {
    pub groups: Vec<String>,
    pub imus: Vec<String>,
    /// Omit IMUs entirely, including any that have yet to produce a sample. Requires an empty `imus`.
    pub exclude_imus: bool,
    pub timeout: Duration,
}

impl Default for StateFrameOptions {
    fn default() -> Self {
        Self {
            groups: vec![],
            imus: vec![],
            exclude_imus: false,
            timeout: Duration::from_secs(5),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct StateFrameMotor {
    pub sample_monotonic_ns: u64,
    pub sample_age_ns: u64,
    pub group: String,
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
}

#[derive(Clone, Debug, PartialEq)]
pub struct HardwareStateFrame {
    pub motors: Vec<StateFrameMotor>,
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
            groups: options.groups,
            imus: options.imus,
            exclude_imus: options.exclude_imus,
        };
        let mut client = self.hardware.clone();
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
        let groups: BTreeSet<_> = if selection.groups.is_empty() {
            self.group_names().collect()
        } else {
            selection.groups.iter().map(String::as_str).collect()
        };
        let imus = if selection.imus.is_empty() && !selection.exclude_imus {
            self.imus().map(|imu| imu.name.as_str()).collect()
        } else {
            selection.imus.iter().map(String::as_str).collect()
        };
        let motors = self
            .motors()
            .filter(|motor| groups.contains(motor.group()))
            .map(|motor| motor.name())
            .collect();
        require_complete(
            "group",
            &groups,
            response.groups.iter().map(|group| group.group.as_str()),
        )?;
        require_complete(
            "IMU",
            &imus,
            response.imus.iter().map(|imu| imu.imu_name.as_str()),
        )?;
        require_complete(
            "motor",
            &motors,
            response
                .motors
                .iter()
                .map(|motor| motor.motor_name.as_str()),
        )?;

        let motors = response
            .motors
            .into_iter()
            .map(|motor| {
                let configured = self
                    .inventory
                    .motors
                    .get(&motor.motor_name)
                    .filter(|configured| configured.group() == motor.group)
                    .ok_or_else(|| {
                        Error::Protocol(format!(
                            "state frame references invalid motor {:?}",
                            motor.motor_name
                        ))
                    })?;
                Ok(StateFrameMotor {
                    sample_monotonic_ns: motor.sample_monotonic_ns,
                    sample_age_ns: motor.sample_age_ns,
                    group: motor.group,
                    motor: motor.motor_name,
                    coordinate: configured.coordinate().into(),
                    position: motor.position,
                    velocity: motor.velocity,
                    torque: motor.torque,
                    temperature: motor.temperature,
                    fault_bits: motor.fault_bits,
                    mode_status: motor.mode_status,
                })
            })
            .collect::<Result<_, Error>>()?;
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
        let groups = response
            .groups
            .into_iter()
            .map(|group| StateFrameGroup {
                sample_monotonic_ns: group.sample_monotonic_ns,
                sample_age_ns: group.sample_age_ns,
                group: group.group,
                state: EnumValue::from_raw(group.state),
                cause: EnumValue::from_raw(group.cause),
                detail: group.detail,
                command_count: group.command_count,
                control_tick: group.control_tick,
                jitter_us: group.jitter_us,
            })
            .collect();
        Ok(HardwareStateFrame {
            motors,
            imus,
            groups,
            captured_monotonic_ns: response.captured_monotonic_ns,
            oldest_sample_age_ns: response.oldest_sample_age_ns,
            sample_span_ns: response.sample_span_ns,
            received_at,
            round_trip,
        })
    }
}

fn require_complete<'a>(
    kind: &str,
    expected: &BTreeSet<&str>,
    names: impl ExactSizeIterator<Item = &'a str>,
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

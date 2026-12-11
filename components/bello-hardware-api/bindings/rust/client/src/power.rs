use crate::duration::check_rpc_deadline;
use crate::{DeviceStatus, Error, Robot};
use bello_hardware_api as proto;
pub use proto::power_board_sample::Reading as PowerReading;
use proto::watch_telemetry_response::Payload;
use std::collections::{BTreeMap, HashSet};
use std::time::{Duration, Instant};

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn freshness_optional_soc_and_malformed_samples() {
        let board = PowerBoard {
            name: "power".into(),
            serial_device: "uart".into(),
            profile: "agx".into(),
            stale_timeout: Duration::from_secs(3),
            sync_period: Duration::from_secs(1),
            initial_status: None,
        };
        let sample = proto::PowerBoardSample {
            sequence: 255,
            sample_age_ms: 4000,
            stale: false,
            reading: Some(proto::power_board_sample::Reading::Battery(
                proto::PowerBattery {
                    voltage_v: 48.,
                    current_a: -1.,
                    soc_percent: None,
                },
            )),
        };
        let mut value = proto::PowerBoardTelemetry {
            board_name: board.name.clone(),
            samples: vec![sample.clone()],
            ..Default::default()
        };
        let snapshot = PowerBoardSnapshot::decode(value.clone(), &board, 1).unwrap();
        assert!(snapshot.is_stale(&snapshot.samples[0]));
        assert!(matches!(
            snapshot.samples[0].reading,
            PowerReading::Battery(proto::PowerBattery {
                soc_percent: None,
                ..
            })
        ));
        value.samples.push(sample);
        assert!(PowerBoardSnapshot::decode(value.clone(), &board, 1).is_err());
        value.samples.pop();
        value.samples[0].sequence = 256;
        assert!(PowerBoardSnapshot::decode(value, &board, 1).is_err());
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct PowerBoard {
    pub name: String,
    pub serial_device: String,
    pub profile: String,
    pub stale_timeout: Duration,
    pub sync_period: Duration,
    pub initial_status: Option<DeviceStatus>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct PowerSample {
    pub sequence: u8,
    pub age_at_receipt: Duration,
    pub stale_at_receipt: bool,
    pub reading: PowerReading,
}

#[derive(Clone, Debug, PartialEq)]
pub struct PowerBoardSnapshot {
    pub monotonic_ns: u64,
    pub board: String,
    pub connection_generation: u64,
    pub status: Option<DeviceStatus>,
    pub samples: Vec<PowerSample>,
    pub invalid_frames: u64,
    pub unknown_frames: u64,
    pub stale_timeout: Duration,
    received: Instant,
}

impl PowerBoardSnapshot {
    pub fn age(&self, sample: &PowerSample) -> Duration {
        sample
            .age_at_receipt
            .saturating_add(self.received.elapsed())
    }
    pub fn is_stale(&self, sample: &PowerSample) -> bool {
        sample.stale_at_receipt || self.age(sample) >= self.stale_timeout
    }

    pub(crate) fn decode(
        value: proto::PowerBoardTelemetry,
        board: &PowerBoard,
        monotonic_ns: u64,
    ) -> Result<Self, Error> {
        let invalid = || Error::Protocol("invalid power board telemetry".into());
        let rail =
            |v: &proto::PowerVoltageCurrent| v.voltage_v.is_finite() && v.current_a.is_finite();
        let flags = |v: &proto::PowerFlags| v.active_names.len() <= 32;
        let mut seen = HashSet::new();
        let mut samples = Vec::new();
        for sample in value.samples {
            let reading = sample.reading.ok_or_else(invalid)?;
            let valid = match &reading {
                PowerReading::Battery(v) => {
                    v.voltage_v.is_finite()
                        && v.current_a.is_finite()
                        && v.soc_percent.is_none_or(|x| (0.0..=100.0).contains(&x))
                }
                PowerReading::Gpi(_) | PowerReading::TickCount(_) => true,
                PowerReading::Iwc(v) => {
                    v.info.as_ref().is_some_and(flags)
                        && v.warning.as_ref().is_some_and(flags)
                        && v.critical.as_ref().is_some_and(flags)
                }
                PowerReading::LegacyFault(v) => {
                    v.alarm.as_ref().is_some_and(flags) && v.fault.as_ref().is_some_and(flags)
                }
                PowerReading::Environment(v) => {
                    v.temperature_c.is_finite() && v.pressure_pa.is_finite()
                }
                PowerReading::LocalRails(v) => {
                    v.rail_20v0.as_ref().is_some_and(rail)
                        && v.rail_5v0.as_ref().is_some_and(rail)
                        && v.rail_3v3.as_ref().is_some_and(rail)
                }
                PowerReading::MotorRail(v) => rail(v),
                PowerReading::Encoder(v) => v.left_rpm.is_finite() && v.right_rpm.is_finite(),
            };
            if !valid || !seen.insert(std::mem::discriminant(&reading)) {
                return Err(invalid());
            }
            samples.push(PowerSample {
                sequence: sample.sequence.try_into().map_err(|_| invalid())?,
                age_at_receipt: Duration::from_millis(sample.sample_age_ms),
                stale_at_receipt: sample.stale,
                reading,
            });
        }
        Ok(Self {
            monotonic_ns,
            board: value.board_name,
            connection_generation: value.connection_generation,
            status: value.status.map(Into::into),
            samples,
            invalid_frames: value.invalid_frames,
            unknown_frames: value.unknown_frames,
            stale_timeout: board.stale_timeout,
            received: Instant::now(),
        })
    }
}

/// Selects the power boards for one `Robot::read_power` call.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PowerReadOptions {
    /// Board names from inventory. An empty list selects every configured board.
    pub boards: Vec<String>,
    /// Time to wait for one snapshot per selected board.
    pub timeout: Duration,
}

impl Default for PowerReadOptions {
    fn default() -> Self {
        Self {
            boards: Vec::new(),
            timeout: Duration::from_secs(5),
        }
    }
}

impl Robot {
    /// Reads one snapshot per selected power board, sorted by board name. Each call opens a
    /// telemetry stream and closes it when every board has reported. A board can report no
    /// samples yet. Sample ages include the time since the read started.
    pub async fn read_power(
        &self,
        options: PowerReadOptions,
    ) -> Result<Vec<PowerBoardSnapshot>, Error> {
        check_rpc_deadline("power read", options.timeout)?;
        let configured = &self.inventory.power_boards;
        let boards: BTreeMap<&str, &PowerBoard> = if options.boards.is_empty() {
            configured
                .iter()
                .map(|(name, board)| (name.as_str(), board))
                .collect()
        } else {
            options
                .boards
                .iter()
                .map(|name| {
                    configured
                        .get_key_value(name)
                        .map(|(name, board)| (name.as_str(), board))
                        .ok_or_else(|| {
                            Error::InvalidArgument(format!("unknown power board {name:?}"))
                        })
                })
                .collect::<Result<_, _>>()?
        };
        if boards.is_empty() {
            return Ok(Vec::new());
        }
        let started = Instant::now();
        let mut request = tonic::Request::new(proto::WatchTelemetryRequest {
            inventory_fingerprint: self.inventory.fingerprint.to_vec(),
            include_power_boards: true,
            power_boards: boards.keys().map(|name| name.to_string()).collect(),
            ..Default::default()
        });
        request.set_timeout(options.timeout);
        let read = async {
            let mut stream = self
                .reads
                .client
                .clone()
                .watch_telemetry(request)
                .await?
                .into_inner();
            let mut snapshots = BTreeMap::new();
            while snapshots.len() < boards.len() {
                let event = stream.message().await?.ok_or_else(|| {
                    Error::Protocol(
                        "power telemetry stream ended before all boards responded".into(),
                    )
                })?;
                let Some(Payload::PowerBoard(value)) = event.payload else {
                    continue;
                };
                let (&name, board) = boards
                    .get_key_value(value.board_name.as_str())
                    .ok_or_else(|| Error::Protocol("unexpected power board".into()))?;
                let mut snapshot = PowerBoardSnapshot::decode(value, board, event.monotonic_ns)?;
                let elapsed = started.elapsed();
                for sample in &mut snapshot.samples {
                    sample.age_at_receipt = sample.age_at_receipt.saturating_add(elapsed);
                }
                snapshots.insert(name, snapshot);
            }
            Ok(snapshots.into_values().collect())
        };
        tokio::time::timeout(options.timeout, read)
            .await
            .map_err(|_| tonic::Status::deadline_exceeded("power board read timed out"))?
    }
}

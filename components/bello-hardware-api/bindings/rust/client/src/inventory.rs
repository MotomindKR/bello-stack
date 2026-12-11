use std::collections::{BTreeMap, btree_map::Entry};
use std::sync::Arc;

use bello_hardware_api as proto;
pub use proto::{BusInfo, ImuInfo, MotorLimits, SerialDeviceInfo};

use crate::{DeviceState, EnumValue, Error, GroupState};

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DeviceStatus {
    state: EnumValue<DeviceState>,
    detail: String,
    transition_count: u64,
}

impl DeviceStatus {
    pub fn state(&self) -> EnumValue<DeviceState> {
        self.state
    }

    pub fn detail(&self) -> &str {
        &self.detail
    }

    pub fn transition_count(&self) -> u64 {
        self.transition_count
    }
}

impl From<proto::DeviceStatus> for DeviceStatus {
    fn from(status: proto::DeviceStatus) -> Self {
        Self {
            state: EnumValue::from_raw(status.state),
            detail: status.detail,
            transition_count: status.transition_count,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Motor {
    pub(crate) name: String,
    pub(crate) coordinate: String,
    pub(crate) group: String,
    pub(crate) bus: String,
    pub(crate) id: u32,
    pub(crate) model: String,
    pub(crate) firmware_version: Option<String>,
    pub(crate) direction: i32,
    pub(crate) limits: MotorLimits,
    pub(crate) initial_status: Option<DeviceStatus>,
}

impl Motor {
    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn coordinate(&self) -> &str {
        &self.coordinate
    }

    pub fn group(&self) -> &str {
        &self.group
    }

    pub fn bus(&self) -> &str {
        &self.bus
    }

    pub fn id(&self) -> u32 {
        self.id
    }

    pub fn firmware_version(&self) -> Option<&str> {
        self.firmware_version.as_deref()
    }

    pub fn model(&self) -> &str {
        &self.model
    }

    pub fn direction(&self) -> i32 {
        self.direction
    }

    pub fn limits(&self) -> &MotorLimits {
        &self.limits
    }

    pub fn initial_status(&self) -> Option<&DeviceStatus> {
        self.initial_status.as_ref()
    }
}

#[derive(Clone, Debug)]
pub(crate) struct GroupDefinition {
    pub(crate) id: u32,
    pub(crate) name: String,
    pub(crate) control_rate_hz: f64,
    pub(crate) initial_state: EnumValue<GroupState>,
    pub(crate) motors: Arc<[Motor]>,
    pub(crate) fingerprint: [u8; 32],
}

#[derive(Debug)]
pub(crate) struct Inventory {
    pub(crate) fingerprint: [u8; 32],
    pub(crate) buses: BTreeMap<String, BusInfo>,
    pub(crate) groups: BTreeMap<String, Arc<GroupDefinition>>,
    pub(crate) motors: BTreeMap<String, Motor>,
    pub(crate) coordinates: BTreeMap<String, String>,
    motor_ids: BTreeMap<u32, String>,
    group_ids: BTreeMap<u32, String>,
    pub(crate) serial_devices: BTreeMap<String, SerialDeviceInfo>,
    pub(crate) hands: BTreeMap<String, proto::HandInfo>,
    pub(crate) imus: BTreeMap<String, ImuInfo>,
    pub(crate) power_boards: BTreeMap<String, crate::PowerBoard>,
}

fn insert_named<T>(
    index: &mut BTreeMap<String, T>,
    kind: &str,
    name: String,
    value: T,
) -> Result<(), Error> {
    if name.trim().is_empty() {
        return Err(Error::InvalidInventory(format!("{kind} has an empty name")));
    }
    match index.entry(name) {
        Entry::Vacant(entry) => {
            entry.insert(value);
            Ok(())
        }
        Entry::Occupied(entry) => Err(Error::InvalidInventory(format!(
            "duplicate {kind} {:?}",
            entry.key()
        ))),
    }
}

impl Inventory {
    pub(crate) fn motor_by_id(&self, id: u32) -> Result<&Motor, Error> {
        self.motor_ids
            .get(&id)
            .and_then(|name| self.motors.get(name))
            .ok_or_else(|| Error::Protocol(format!("unknown motor ID {id}")))
    }

    pub(crate) fn group_by_id(&self, id: u32) -> Result<&GroupDefinition, Error> {
        self.group_ids
            .get(&id)
            .and_then(|name| self.groups.get(name))
            .map(AsRef::as_ref)
            .ok_or_else(|| Error::Protocol(format!("unknown group ID {id}")))
    }

    pub(crate) fn from_proto(response: proto::ListHardwareResponse) -> Result<Self, Error> {
        let fingerprint = response
            .inventory_fingerprint
            .try_into()
            .map_err(|_| Error::InvalidInventory("invalid inventory fingerprint".into()))?;
        let mut buses = BTreeMap::new();
        for bus in response.buses {
            insert_named(&mut buses, "bus", bus.name.clone(), bus)?;
        }

        let mut serial_devices = BTreeMap::new();
        for serial in response.serial_devices {
            insert_named(
                &mut serial_devices,
                "serial device",
                serial.name.clone(),
                serial,
            )?;
        }

        let mut motors = BTreeMap::new();
        let mut coordinates = BTreeMap::new();
        let mut addresses = BTreeMap::new();
        let mut motor_ids = BTreeMap::new();
        let mut group_ids = BTreeMap::new();
        for motor in response.motors {
            let address = motor.address.ok_or_else(|| {
                Error::InvalidInventory(format!("motor {:?} has no bus address", motor.name))
            })?;
            let limits = motor.limits.ok_or_else(|| {
                Error::InvalidInventory(format!(
                    "motor {:?} has no resolved command limits",
                    motor.name
                ))
            })?;
            insert_named(
                &mut coordinates,
                "coordinate",
                motor.coordinate.clone(),
                motor.name.clone(),
            )?;
            if motor.motor_id == 0
                || motor_ids
                    .insert(motor.motor_id, motor.name.clone())
                    .is_some()
            {
                return Err(Error::InvalidInventory(format!(
                    "invalid or duplicate motor ID {}",
                    motor.motor_id
                )));
            }
            if addresses
                .insert((address.bus.clone(), address.id), motor.name.clone())
                .is_some()
            {
                return Err(Error::InvalidInventory(format!(
                    "duplicate motor address {}:{}",
                    address.bus, address.id
                )));
            }
            let resolved = Motor {
                name: motor.name,
                coordinate: motor.coordinate,
                group: motor.group.clone(),
                bus: address.bus,
                id: address.id,
                model: motor.model,
                firmware_version: motor.firmware_version,
                direction: motor.direction,
                limits,
                initial_status: motor.status.map(Into::into),
            };
            insert_named(&mut motors, "motor", resolved.name.clone(), resolved)?;
        }

        let mut groups = BTreeMap::new();
        for group in response.groups {
            if group.group_id == 0
                || group_ids
                    .insert(group.group_id, group.name.clone())
                    .is_some()
            {
                return Err(Error::InvalidInventory(format!(
                    "invalid or duplicate group ID {}",
                    group.group_id
                )));
            }
            let fingerprint = group.layout_fingerprint.try_into().map_err(|_| {
                Error::InvalidInventory(format!(
                    "invalid layout fingerprint for group {:?}",
                    group.name
                ))
            })?;
            let mut members = Vec::with_capacity(group.motors.len());
            for address in group.motors {
                let motor = addresses
                    .remove(&(address.bus, address.id))
                    .and_then(|name| motors.get(&name))
                    .filter(|m| m.group == group.name)
                    .ok_or_else(|| {
                        Error::InvalidInventory(format!(
                            "group {:?} contains an invalid or duplicate motor address",
                            group.name
                        ))
                    })?;
                members.push(motor.clone());
            }
            insert_named(
                &mut groups,
                "group",
                group.name.clone(),
                Arc::new(GroupDefinition {
                    id: group.group_id,
                    name: group.name,
                    control_rate_hz: group.control_rate_hz,
                    initial_state: EnumValue::from_raw(group.state),
                    motors: members.into(),
                    fingerprint,
                }),
            )?;
        }
        if let Some(name) = addresses.values().next() {
            return Err(Error::InvalidInventory(format!(
                "motor {name:?} does not belong to a group layout"
            )));
        }

        let mut hands = BTreeMap::new();
        for hand in response.hands {
            insert_named(&mut hands, "hand", hand.name.clone(), hand)?;
        }
        let mut imus = BTreeMap::new();
        for imu in response.imus {
            insert_named(&mut imus, "IMU", imu.name.clone(), imu)?;
        }
        let mut power_boards = BTreeMap::new();
        for board in response.power_boards {
            insert_named(
                &mut power_boards,
                "power board",
                board.name.clone(),
                crate::PowerBoard {
                    name: board.name,
                    serial_device: board.serial_device,
                    profile: board.profile,
                    stale_timeout: std::time::Duration::from_millis(board.stale_timeout_ms),
                    sync_period: std::time::Duration::from_millis(board.sync_period_ms),
                    initial_status: board.status.map(Into::into),
                },
            )?;
        }
        Ok(Self {
            fingerprint,
            buses,
            groups,
            motors,
            coordinates,
            motor_ids,
            group_ids,
            serial_devices,
            hands,
            imus,
            power_boards,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn inventory() -> proto::ListHardwareResponse {
        let motor = |name: &str, coordinate: &str, id| proto::MotorInfo {
            name: name.into(),
            coordinate: coordinate.into(),
            group: "arms".into(),
            motor_id: id,
            address: Some(proto::MotorAddress {
                bus: "can0".into(),
                id,
            }),
            limits: Some(proto::MotorLimits::default()),
            ..Default::default()
        };
        proto::ListHardwareResponse {
            inventory_fingerprint: vec![4; 32],
            groups: vec![proto::GroupInfo {
                name: "arms".into(),
                group_id: 1,
                layout_fingerprint: vec![3; 32],
                motors: [1, 2]
                    .map(|id| proto::MotorAddress {
                        bus: "can0".into(),
                        id,
                    })
                    .into(),
                ..Default::default()
            }],
            motors: vec![
                motor("elbow_motor", "elbow", 2),
                motor("shoulder_motor", "shoulder", 1),
            ],
            ..Default::default()
        }
    }

    #[test]
    fn uses_declared_order_even_if_inventory_is_shuffled() {
        let inventory = Inventory::from_proto(inventory()).unwrap();
        let group = &inventory.groups["arms"];
        assert_eq!(group.motors[0].coordinate(), "shoulder");
        assert_eq!(group.motors[1].coordinate(), "elbow");
    }

    #[test]
    fn rejects_missing_motor_limits() {
        let mut missing = inventory();
        missing.motors[0].limits = None;
        assert!(matches!(
            Inventory::from_proto(missing),
            Err(Error::InvalidInventory(detail)) if detail.contains("no resolved command limits")
        ));
    }
}

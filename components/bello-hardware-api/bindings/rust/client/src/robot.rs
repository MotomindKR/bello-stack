use std::fmt;
use std::sync::Arc;

use bello_hardware_api::hardware_service_client::HardwareServiceClient;
use bello_hardware_api::{GetHandStateRequest, ListHardwareRequest, ListHardwareResponse};
use tonic::transport::Channel;

use crate::inventory::{GroupDefinition, Inventory, Motor};
use crate::unary::UnaryClient;
use crate::{
    ConnectOptions, EnumValue, Error, GroupState, Maintenance, RobotStates, StateStreamOptions,
};

/// Connected robot with a cached hardware inventory.
#[derive(Clone)]
pub struct Robot {
    pub(crate) maintenance: Maintenance,
    pub(crate) reads: Arc<UnaryClient<HardwareServiceClient<Channel>>>,
    pub(crate) hardware: HardwareServiceClient<Channel>,
    pub(crate) inventory: Arc<Inventory>,
}

impl Robot {
    /// Connects to the daemon and caches its hardware inventory before returning.
    pub async fn connect(options: impl Into<ConnectOptions>) -> Result<Self, Error> {
        let options = options.into();
        let connect_timeout = options.connect_timeout;
        let read_timeout = options.read_timeout;
        let maintenance_timeout = options.maintenance_timeout;
        let endpoint = options.into_endpoint()?;
        tokio::time::timeout(connect_timeout, async {
            let channel = endpoint.connect().await?;
            let maintenance = Maintenance::new(channel.clone(), maintenance_timeout);
            let hardware = HardwareServiceClient::new(channel);
            let reads = Arc::new(UnaryClient::new(hardware.clone(), read_timeout));
            let inventory = Arc::new(Inventory::from_proto(reads.list_hardware().await?)?);
            Ok(Self {
                maintenance,
                reads,
                hardware,
                inventory,
            })
        })
        .await
        .map_err(|_| {
            tonic::Status::deadline_exceeded("connecting and reading inventory timed out")
        })?
    }

    /// Refreshes this handle's inventory. Earlier clones, groups, and readers retain their snapshot.
    pub async fn refresh_inventory(&mut self) -> Result<(), Error> {
        self.inventory = Arc::new(Inventory::from_proto(self.reads.list_hardware().await?)?);
        Ok(())
    }

    /// Selects a group by name, or selects the only configured group when the name is absent.
    pub fn group(&self, name: Option<&str>) -> Result<MotorGroup, Error> {
        let groups = &self.inventory.groups;
        let definition = match name {
            Some(name) => groups
                .get(name)
                .ok_or_else(|| Error::UnknownGroup(name.into()))?,
            None => groups
                .values()
                .next()
                .filter(|_| groups.len() == 1)
                .ok_or_else(|| {
                    Error::InvalidArgument(
                        "group selection without a name requires exactly one configured group"
                            .into(),
                    )
                })?,
        };
        Ok(MotorGroup {
            robot: self.clone(),
            definition: Arc::clone(definition),
        })
    }

    pub fn group_names(&self) -> impl ExactSizeIterator<Item = &str> {
        self.inventory.groups.keys().map(String::as_str)
    }

    pub fn motors(&self) -> impl ExactSizeIterator<Item = &Motor> {
        self.inventory.motors.values()
    }

    /// Returns configured CAN buses in stable name order.
    pub fn buses(&self) -> impl ExactSizeIterator<Item = &crate::BusInfo> {
        self.inventory.buses.values()
    }

    /// Returns configured serial transports in stable name order.
    pub fn serial_devices(&self) -> impl ExactSizeIterator<Item = &crate::SerialDeviceInfo> {
        self.inventory.serial_devices.values()
    }

    /// Returns configured IMUs in stable name order.
    pub fn imus(&self) -> impl ExactSizeIterator<Item = &crate::ImuInfo> {
        self.inventory.imus.values()
    }

    /// Returns configured hands in stable name order.
    pub fn hands(&self) -> impl ExactSizeIterator<Item = &crate::HandInfo> {
        self.inventory.hands.values()
    }

    /// Reads independent position and fault samples, each absent until first received.
    pub async fn hand_state(&self, name: &str) -> Result<crate::HandState, Error> {
        self.reads
            .call(
                GetHandStateRequest { name: name.into() },
                HardwareServiceClient::get_hand_state,
            )
            .await
    }

    pub fn power_boards(&self) -> impl ExactSizeIterator<Item = &crate::PowerBoard> {
        self.inventory.power_boards.values()
    }

    /// Opens a stream of the latest known state, which can be partial.
    pub async fn watch_latest_state(
        &self,
        options: StateStreamOptions,
    ) -> Result<RobotStates, Error> {
        RobotStates::open(self.clone(), options).await
    }
}

impl UnaryClient<HardwareServiceClient<Channel>> {
    pub(crate) async fn list_hardware(&self) -> Result<ListHardwareResponse, Error> {
        self.call(ListHardwareRequest {}, HardwareServiceClient::list_hardware)
            .await
    }
}

impl fmt::Debug for Robot {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("Robot")
            .field("buses", &self.inventory.buses.len())
            .field("groups", &self.inventory.groups.len())
            .field("motors", &self.inventory.motors.len())
            .field("serial_devices", &self.inventory.serial_devices.len())
            .field("imus", &self.inventory.imus.len())
            .finish_non_exhaustive()
    }
}

#[derive(Clone)]
pub struct MotorGroup {
    pub(crate) robot: Robot,
    pub(crate) definition: Arc<GroupDefinition>,
}

impl MotorGroup {
    pub fn name(&self) -> &str {
        &self.definition.name
    }

    pub fn control_rate_hz(&self) -> f64 {
        self.definition.control_rate_hz
    }

    pub fn initial_state(&self) -> EnumValue<GroupState> {
        self.definition.initial_state
    }

    pub fn motors(&self) -> &[Motor] {
        &self.definition.motors
    }

    /// Identifies this group's ordered motor and coordinate layout.
    pub fn layout_fingerprint(&self) -> [u8; 32] {
        self.definition.fingerprint
    }

    pub fn coordinate_names(&self) -> impl ExactSizeIterator<Item = &str> {
        self.definition.motors.iter().map(Motor::coordinate)
    }
}

impl fmt::Debug for MotorGroup {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("MotorGroup")
            .field("name", &self.name())
            .field("control_rate_hz", &self.control_rate_hz())
            .field("motors", &self.motors())
            .finish()
    }
}

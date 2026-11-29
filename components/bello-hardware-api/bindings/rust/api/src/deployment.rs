//! CAN configuration shared by hardwared and its simulator peer.
use serde::Deserialize;

#[derive(Clone, Debug, Deserialize, PartialEq, Eq, Hash)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum BusTransportConfig {
    Socketcan { interface: String },
    Gsusb { serial: String, channel: u8 },
    Sim(bello_sim_can::SimBus),
}

impl BusTransportConfig {
    pub fn label(&self) -> String {
        match self {
            Self::Socketcan { interface } => format!("socketcan:{interface}"),
            Self::Sim(bus) => format!("sim:{}:{}", bus.daemon_port, bus.simulator_port),
            Self::Gsusb { serial, channel } => format!("gsusb:{serial}:{channel}"),
        }
    }
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HandConfig {
    pub name: String,
    pub model: String,
    pub group: String,
    pub bus: String,
    pub can_id: u16,
    pub palm_frame: String,
}

impl HandConfig {
    pub const LINKER_O6: &str = "linker_o6";

    pub fn validate(&self) -> anyhow::Result<()> {
        anyhow::ensure!(!self.name.trim().is_empty(), "empty hand name");
        anyhow::ensure!(
            self.model == Self::LINKER_O6,
            "hand {}: unsupported model {}",
            self.name,
            self.model
        );
        anyhow::ensure!(
            self.can_id <= 0x7ff,
            "hand {}: expected an 11-bit CAN ID",
            self.name
        );
        Ok(())
    }
}

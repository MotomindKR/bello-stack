use std::{
    collections::{BTreeMap, HashSet},
    path::{Path, PathBuf},
    time::Duration,
};

use anyhow::{Context, Result, ensure};
use serde::Deserialize;

use super::{HardwareDescription, validate::load_yaml};
use crate::domain::{BusName, GroupName};

pub(crate) const O6_AXES: [&str; 6] = [
    "thumb_cmc_pitch",
    "thumb_cmc_yaw",
    "index_mcp_pitch",
    "middle_mcp_pitch",
    "ring_mcp_pitch",
    "pinky_mcp_pitch",
];
pub(crate) const O6_REPLY_TIMEOUT: Duration = Duration::from_millis(150);
pub(crate) const O6_TX_PERIOD: Duration = Duration::from_millis(20);

#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub(crate) enum HandMode {
    #[default]
    Disabled,
    Monitor,
    Control,
}

#[derive(Clone, Debug)]
pub(crate) struct HandSpec {
    pub name: String,
    pub bus: BusName,
    pub group: GroupName,
    pub can_id: u16,
    pub palm_frame: String,
    pub mode: HandMode,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Inventory {
    hardware: PathBuf,
    hands: BTreeMap<String, Hand>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Hand {
    model: String,
    group: String,
    bus: String,
    can_id: u16,
    palm_frame: String,
}

pub(super) fn load(
    description_path: &Path,
    description: &HardwareDescription,
    mode: HandMode,
) -> Result<Vec<HandSpec>> {
    let path = description_path.with_file_name("hands.yaml");
    if mode == HandMode::Disabled && !path.try_exists()? {
        return Ok(Vec::new());
    }
    let inventory: Inventory = load_yaml(&path)?;
    let owner = path.with_file_name(inventory.hardware);
    ensure!(
        owner
            .canonicalize()
            .with_context(|| format!("invalid hardware path {}", owner.display()))?
            == description_path.canonicalize()?,
        "{} belongs to a different hardware description",
        path.display()
    );
    ensure!(
        !inventory.hands.is_empty(),
        "empty hand inventory in {}",
        path.display()
    );
    let mut addresses = HashSet::new();
    let mut hands = Vec::new();
    for (name, hand) in inventory.hands {
        ensure!(!name.trim().is_empty(), "empty hand name");
        ensure!(
            hand.model == "linker_o6",
            "hand {name}: unsupported model {}",
            hand.model
        );
        ensure!(
            description
                .motor_groups
                .iter()
                .any(|group| group.name == hand.group),
            "hand {name}: unknown parent group {}",
            hand.group
        );
        ensure!(
            description
                .logical_buses
                .iter()
                .any(|bus| bus.name == hand.bus && bus.bitrate == 1_000_000),
            "hand {name}: expected a declared 1 Mbit/s bus, got {}",
            hand.bus
        );
        ensure!(
            hand.can_id <= 0x7ff,
            "hand {name}: expected an 11-bit CAN ID"
        );
        ensure!(
            addresses.insert((hand.bus.clone(), hand.can_id)),
            "duplicate hand CAN address {}:{:#x}",
            hand.bus,
            hand.can_id
        );
        hands.push(HandSpec {
            name,
            group: hand.group.into(),
            bus: hand.bus.into(),
            can_id: hand.can_id,
            palm_frame: hand.palm_frame,
            mode,
        });
    }
    Ok(hands)
}

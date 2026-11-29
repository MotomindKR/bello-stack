use std::{collections::HashSet, time::Duration};

use anyhow::{Result, ensure};
use serde::Deserialize;

use super::{GroupConfig, LogicalBusConfig};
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

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct HandConfig {
    name: String,
    model: String,
    group: String,
    bus: String,
    can_id: u16,
    palm_frame: String,
}

pub(super) fn resolve(
    declarations: Vec<HandConfig>,
    groups: &[GroupConfig],
    buses: &[LogicalBusConfig],
    mode: HandMode,
) -> Result<Vec<HandSpec>> {
    ensure!(
        mode == HandMode::Disabled || !declarations.is_empty(),
        "hand_mode requires hands in the hardware description"
    );
    let mut addresses = HashSet::new();
    let mut hands = Vec::new();
    for hand in declarations {
        let name = hand.name;
        ensure!(!name.trim().is_empty(), "empty hand name");
        ensure!(
            hand.model == "linker_o6",
            "hand {name}: unsupported model {}",
            hand.model
        );
        ensure!(
            groups.iter().any(|group| group.name == hand.group),
            "hand {name}: unknown parent group {}",
            hand.group
        );
        ensure!(
            buses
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
    hands.sort_by(|a, b| a.name.cmp(&b.name));
    ensure!(
        hands.windows(2).all(|pair| pair[0].name != pair[1].name),
        "duplicate hand name"
    );
    Ok(hands)
}

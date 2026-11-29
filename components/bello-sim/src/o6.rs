//! Register-level Linker O6 peer. The URDF palm and fingers remain rigid.
use std::collections::BTreeMap;

use anyhow::{Result, ensure};
use bello_sim_can::StandardFrame;

use bello_hardware_api::deployment::HandConfig;

const POSITION: u8 = 0x01;
const FAULT: u8 = 0x35;

#[derive(Default)]
pub(crate) struct O6Hands {
    positions: BTreeMap<u16, [u8; 6]>,
}

impl O6Hands {
    pub fn add(&mut self, hand: &HandConfig) -> Result<()> {
        hand.validate()?;
        ensure!(
            self.positions.insert(hand.can_id, [0; 6]).is_none(),
            "duplicate hand CAN address {}:{:#x}",
            hand.bus,
            hand.can_id
        );
        Ok(())
    }

    pub fn handle(&mut self, frame: StandardFrame) -> Option<StandardFrame> {
        let positions = self.positions.get_mut(&frame.id())?;
        let values = match frame.data() {
            [POSITION] => positions,
            [FAULT] => &[0; 6],
            [POSITION, values @ ..] if values.len() == 6 => {
                positions.copy_from_slice(values);
                return None;
            }
            _ => return None,
        };
        let mut data = [0; 7];
        data[0] = frame.data()[0];
        data[1..].copy_from_slice(values);
        StandardFrame::new(frame.id(), &data)
    }
}

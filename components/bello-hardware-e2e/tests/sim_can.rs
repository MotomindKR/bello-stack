#![cfg(unix)]

#[allow(dead_code)]
mod support;

use support::{
    pair::{spawn_pair, spawn_pair_with_config},
    scenario::wait_for_frame,
    sim,
};

#[path = "sim_can/lower_body.rs"]
mod lower_body;

#[path = "sim_can/power_warning.rs"]
mod power_warning;

#[path = "sim_can/hands.rs"]
mod hands;

#[path = "sim_can/configuration.rs"]
mod configuration;

#[path = "sim_can/model_identity.rs"]
mod model_identity;

use std::fs;
use std::time::Duration;

use anyhow::Result;
use bello_hardware_api::GroupState;
use support::scenario::{HardwareClient, acquire, disable, enable, inventory, recover};
use tokio::time::{sleep, timeout};

#[tokio::test]
async fn queued_sim_feedback_keeps_its_age() -> Result<()> {
    let bus = sim::bus(22001, 22002);
    let (_directory, endpoint, mut daemon, mut emulator) = spawn_pair(22000, bus)?;
    support::scenario::queued_feedback_keeps_its_age(
        &endpoint,
        &mut daemon,
        &mut emulator,
        |frames| {
            let sender = bus.open_simulator()?;
            for frame in frames {
                sender.send(frame)?;
            }
            Ok(())
        },
    )
    .await
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn control_fault_and_recovery() -> Result<()> {
    let (_directory, endpoint, mut daemon, mut emulator) =
        spawn_pair(22020, sim::bus(22021, 22022))?;
    let deadline = Duration::from_secs(8);
    let client =
        support::scenario::connect(&endpoint, deadline, &mut daemon, &mut emulator).await?;
    support::scenario::run(client, &endpoint, deadline, &mut daemon, &mut emulator).await
}

#![cfg(unix)]

#[allow(dead_code)]
mod support;

use support::{
    pair::{spawn_pair, spawn_pair_with_config},
    scenario::wait_for_frame,
    sim,
};

#[path = "sim_can/cad_ankle.rs"]
mod cad_ankle;

#[path = "sim_can/lower_body.rs"]
mod lower_body;

#[path = "sim_can/power_warning.rs"]
mod power_warning;

#[path = "sim_can/hands.rs"]
mod hands;

#[path = "sim_can/configuration.rs"]
mod configuration;

#[path = "sim_can/enable_order.rs"]
mod enable_order;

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

#[tokio::test]
async fn state_frame_can_omit_an_offline_imu() -> Result<()> {
    use bello_hardware_api::GetStateFrameRequest;
    use bello_hardware_client::{Robot, StateFrameOptions};
    use std::io::Write;

    let bus = sim::bus(22401, 22402);
    let (_directory, endpoint, mut daemon, mut emulator) =
        spawn_pair_with_config(22400, bus, bus, |dir| {
            let mut description = fs::OpenOptions::new()
                .append(true)
                .open(dir.join("e2e-hardware.yaml"))?;
            writeln!(
                description,
                "
serial_devices:
  - {{name: uart, baud_rate: 460800}}
imus:
  - {{name: body, serial_device: uart, source_frame: base, output_frame: base}}"
            )?;
            let mut deployment = fs::OpenOptions::new()
                .append(true)
                .open(dir.join("hardwared.yaml"))?;
            writeln!(
                deployment,
                "serial_ports: {{uart: {}}}",
                dir.join("absent_imu").display()
            )?;
            Ok(())
        })?;
    let deadline = Duration::from_secs(5);
    let mut raw =
        support::scenario::connect(&endpoint, deadline, &mut daemon, &mut emulator).await?;
    let robot = Robot::connect(endpoint).await?;
    let frame = robot
        .state_frame(StateFrameOptions {
            imus: Some(vec![]),
            ..Default::default()
        })
        .await?;
    assert_eq!(frame.groups[0].motors.len(), 2);
    assert_eq!(frame.groups[0].status.group, "e2e_group");
    assert!(frame.imus.is_empty());

    let stale = raw
        .get_state_frame(GetStateFrameRequest {
            exclude_imus: true,
            ..Default::default()
        })
        .await
        .unwrap_err();
    assert_eq!(stale.code(), tonic::Code::Aborted);
    let request = support::scenario::state_frame_request(&raw).await?;
    for imus in [vec![], vec!["body".into()]] {
        let incomplete = raw
            .get_state_frame(GetStateFrameRequest {
                imus,
                ..request.clone()
            })
            .await
            .unwrap_err();
        assert_eq!(incomplete.code(), tonic::Code::FailedPrecondition);
    }
    let conflict = raw
        .get_state_frame(GetStateFrameRequest {
            imus: vec!["body".into()],
            exclude_imus: true,
            ..request
        })
        .await
        .unwrap_err();
    assert_eq!(conflict.code(), tonic::Code::InvalidArgument);
    Ok(())
}

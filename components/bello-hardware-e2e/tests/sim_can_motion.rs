#[allow(dead_code)]
mod support;

use std::time::Duration;

use anyhow::{Context, Result};
use bello_hardware_api::{GetStateFrameRequest, GroupState, MotorCommand};
use support::pair::spawn_pair;
use support::scenario::{
    acquire, enable, inventory, poll_until, recover, start_control, wait_for_frame,
};
use support::sim;
use tokio::time::{sleep, timeout};

#[tokio::test]
async fn simulated_can_delivers_motion_and_faults_when_emulator_stops() -> Result<()> {
    let (_directory, endpoint, mut daemon, mut emulator) =
        spawn_pair(22010, sim::bus(22011, 22012))?;
    let deadline = Duration::from_secs(5);
    let mut client =
        support::scenario::connect(&endpoint, deadline, &mut daemon, &mut emulator).await?;
    support::scenario::wait_for_motors_online(&client, deadline, &mut daemon, &mut emulator)
        .await?;
    let group = "e2e_group";
    let lease = acquire(&client, group, "sim-can-test", 30000).await?;
    enable(&client, &lease).await?;
    let commands = [("e2e_motor_1", 0.1), ("e2e_motor_2", -0.1)]
        .into_iter()
        .map(|(motor, position)| MotorCommand {
            motor_name: motor.into(),
            position,
            kp: 20.0,
            kd: 1.0,
            ..Default::default()
        })
        .collect();
    start_control(&client, &lease, 200, commands).await?;
    wait_for_frame(&client, |frame| {
        frame
            .motors
            .iter()
            .any(|m| m.motor_name == "e2e_motor_1" && m.position > 0.01)
            && frame
                .motors
                .iter()
                .any(|m| m.motor_name == "e2e_motor_2" && m.position < -0.01)
    })
    .await
    .context("waiting for commanded motor motion")?;
    emulator.stop();
    timeout(deadline, async {
        loop {
            if inventory(&client).await?.groups[0].state == GroupState::Fault as i32 {
                return anyhow::Ok(());
            }
            sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .context("losing the simulator did not fault the active group")??;
    let before_restart = client
        .get_state_frame(GetStateFrameRequest::default())
        .await?
        .into_inner()
        .captured_monotonic_ns;
    emulator.restart()?;
    wait_for_frame(&client, |frame| {
        frame.motors.len() == 2
            && frame
                .motors
                .iter()
                .all(|m| m.sample_monotonic_ns > before_restart)
    })
    .await
    .context("waiting for fresh feedback from the restarted emulator")?;
    // Feedback can resume before the daemon has rediscovered both firmware versions.
    let hardware = poll_until(deadline, async || {
        let hardware = inventory(&client).await?;
        let identified = hardware.motors.len() == 2
            && hardware.motors.iter().all(|m| m.firmware_version.is_some());
        Ok(identified.then_some(hardware))
    })
    .await
    .context("waiting for motor identification after emulator restart")?;
    assert_eq!(hardware.groups[0].state, GroupState::Fault as i32);
    assert_eq!(
        recover(&client, &lease).await?,
        GroupState::Idle,
        "group after recovery: {:?}",
        client
            .get_state_frame(GetStateFrameRequest::default())
            .await?
            .into_inner()
            .groups
    );
    Ok(())
}

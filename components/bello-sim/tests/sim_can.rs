use anyhow::{Result, ensure};
use bello_sim::runtime::{RunConfig, run};
mod support;
use robstride_emulator::config::CanInterface;
use robstride_protocol::{
    ControlCommand, MotorParams, active_report_frame, control_frame, enable_frame,
    param_write_u8_frame, parse_feedback,
};
use std::io::ErrorKind;
use std::path::Path;
use std::time::Duration;

#[test]
fn motor_follows_position_commands_over_sim_can() -> Result<()> {
    let profile = Path::new(env!("CARGO_MANIFEST_DIR")).join("config/emulator_milly.yaml");
    let mut config = RunConfig::load(&profile, None)?;
    let (bus, client, simulator_port) = support::reserve_bus()?;
    client.set_read_timeout(Some(Duration::from_millis(10)))?;
    config
        .bus_interfaces
        .insert("can0".into(), CanInterface::Sim(bus));
    config.settings.pose.listen.set_port(0);
    drop(simulator_port);

    let params = MotorParams::for_model("RS_06", 1).unwrap();
    let physics = std::thread::spawn(move || run(config, Some(Duration::from_secs(1))));
    let mut target = 0.3;
    let mut reversed = false;
    while !physics.is_finished() {
        for request in [
            active_report_frame(0, 1, true),
            param_write_u8_frame(0, 1, 0x7005, 0),
            enable_frame(0, 1),
            control_frame(
                params,
                ControlCommand {
                    motor_id: 1,
                    position: target,
                    kp: 40.,
                    kd: 3.,
                    ..Default::default()
                },
            ),
        ] {
            client.send(request)?;
        }
        match client.recv() {
            Ok(frame) => {
                if let Some(feedback) = parse_feedback(&frame, params) {
                    ensure!(feedback.motor_id == 1);
                    if feedback.position > 0.15 {
                        target = -0.3;
                    } else if target < 0. && feedback.position < -0.15 {
                        reversed = true;
                        break;
                    }
                }
            }
            Err(e) if matches!(e.kind(), ErrorKind::TimedOut | ErrorKind::WouldBlock) => {}
            Err(e) => return Err(e.into()),
        }
    }
    physics.join().unwrap()?;
    ensure!(
        reversed,
        "simulated joint did not follow both position targets"
    );
    Ok(())
}

#[test]
fn gimbal_only_deployment_releases_startup_hold_without_arm_commands() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (bus, client, reserved) = support::reserve_bus()?;
    client.set_read_timeout(Some(Duration::from_millis(10)))?;
    let deployment = tempfile::NamedTempFile::new()?;
    serde_yaml::to_writer(
        &deployment,
        &serde_json::json!({
            "description": root.join("../../descriptions/milly-7dof-gimbal/hardware.yaml"),
            "enabled_groups": ["gimbal"],
            "bus_transports": {"can0": {"type": "sim", "daemon_port": bus.daemon_port, "simulator_port": bus.simulator_port}}
        }),
    )?;
    let mut config = RunConfig::load(
        &root.join("config/emulator_milly_7dof_gimbal.yaml"),
        Some(deployment.path()),
    )?;
    config.settings.pose.listen.set_port(0);
    drop(reserved);
    let physics = std::thread::spawn(move || run(config, Some(Duration::from_secs(1))));
    let params = MotorParams::for_model("RS_05", -1).unwrap();
    let mut moved = false;
    while !physics.is_finished() {
        for id in 11..=13 {
            for request in [
                active_report_frame(0, id, true),
                param_write_u8_frame(0, id, 0x7005, 0),
                enable_frame(0, id),
                control_frame(
                    params,
                    ControlCommand {
                        motor_id: id,
                        position: 0.1,
                        kp: 12.,
                        kd: 0.5,
                        ..Default::default()
                    },
                ),
            ] {
                client.send(request)?;
            }
        }
        match client.recv() {
            Ok(frame) => {
                if let Some(feedback) = parse_feedback(&frame, params) {
                    moved |= feedback.motor_id == 11 && feedback.position.abs() > 0.025;
                }
            }
            Err(e) if matches!(e.kind(), ErrorKind::TimedOut | ErrorKind::WouldBlock) => {}
            Err(e) => return Err(e.into()),
        }
    }
    physics.join().unwrap()?;
    ensure!(moved, "gimbal stayed in its startup hold");
    Ok(())
}

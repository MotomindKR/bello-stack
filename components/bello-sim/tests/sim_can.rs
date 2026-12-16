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
use std::time::{Duration, Instant};

// Send requests at the rate of a 1 kHz control loop. Sending them each time one
// frame is read floods the simulator with tens of thousands of frames per
// second, more than a 1 Mbit/s CAN bus carries.
const REQUEST_PERIOD: Duration = Duration::from_millis(1);

#[test]
fn motor_follows_position_commands_over_sim_can() -> Result<()> {
    let profile = Path::new(env!("CARGO_MANIFEST_DIR")).join("config/emulator_milly.yaml");
    let mut config = RunConfig::load(&profile, None)?;
    let (bus, client) = support::open_bus(23000, 23001)?;
    client.set_read_timeout(Some(Duration::from_millis(10)))?;
    config
        .bus_interfaces
        .insert("can0".into(), CanInterface::Sim(bus));
    config.settings.pose.listen.set_port(0);

    let params = MotorParams::for_model("RS_06", 1).unwrap();
    let physics = std::thread::spawn(move || run(config, Some(Duration::from_secs(1))));
    let mut target = 0.3;
    let mut reversed = false;
    let mut armed = false;
    let mut next_request = Instant::now();
    while !physics.is_finished() {
        if Instant::now() >= next_request {
            next_request = Instant::now() + REQUEST_PERIOD;
            if !armed {
                for request in [
                    active_report_frame(0, 1, true),
                    param_write_u8_frame(0, 1, 0x7005, 0),
                    enable_frame(0, 1),
                ] {
                    client.send(request)?;
                }
            }
            client.send(control_frame(
                params,
                ControlCommand {
                    motor_id: 1,
                    position: target,
                    kp: 40.,
                    kd: 3.,
                    ..Default::default()
                },
            ))?;
        }
        match client.recv() {
            Ok(frame) => {
                if let Some(feedback) = parse_feedback(&frame, params) {
                    ensure!(feedback.motor_id == 1);
                    armed = true;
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
    let (bus, client) = support::open_bus(23010, 23011)?;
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
    let physics = std::thread::spawn(move || run(config, Some(Duration::from_secs(1))));
    let params = MotorParams::for_model("RS_05", -1).unwrap();
    let mut moved = false;
    let mut armed = std::collections::BTreeSet::new();
    let mut next_request = Instant::now();
    while !physics.is_finished() {
        if Instant::now() >= next_request {
            next_request = Instant::now() + REQUEST_PERIOD;
            for id in 11..=13 {
                if !armed.contains(&id) {
                    for request in [
                        active_report_frame(0, id, true),
                        param_write_u8_frame(0, id, 0x7005, 0),
                        enable_frame(0, id),
                    ] {
                        client.send(request)?;
                    }
                }
                client.send(control_frame(
                    params,
                    ControlCommand {
                        motor_id: id,
                        position: 0.1,
                        kp: 12.,
                        kd: 0.5,
                        ..Default::default()
                    },
                ))?;
            }
        }
        match client.recv() {
            Ok(frame) => {
                if let Some(feedback) = parse_feedback(&frame, params) {
                    armed.insert(feedback.motor_id);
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

#[test]
fn o6_reads_and_writes_follow_deployed_bus_and_standard_id() -> Result<()> {
    use bello_sim_can::{StandardFrame, WireFrame};

    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let fixture = root.join("../../descriptions/milly-7dof-o6-gimbal");
    let dir = tempfile::tempdir()?;
    let hardware = dir.path().join("hardware.yaml");
    let mut description: serde_yaml::Value =
        serde_yaml::from_reader(std::fs::File::open(fixture.join("hardware.yaml"))?)?;
    let urdf = fixture.join(description["robot_description"].as_str().unwrap());
    description["robot_description"] = serde_yaml::to_value(urdf)?;
    // Reuse an ID on separate buses and avoid both shipped addresses.
    let id = 0x105;
    for hand in description["hands"].as_sequence_mut().unwrap() {
        hand["can_id"] = serde_yaml::to_value(id)?;
    }
    serde_yaml::to_writer(std::fs::File::create(&hardware)?, &description)?;

    let (bus0, left) = support::open_bus(23020, 23021)?;
    let (bus1, right) = support::open_bus(23022, 23023)?;
    let deployment = dir.path().join("deployment.yaml");
    serde_yaml::to_writer(
        std::fs::File::create(&deployment)?,
        &serde_json::json!({
            "description": hardware,
            "enabled_groups": ["dual_arm"],
            "bus_transports": {
                "can0": {"type": "sim", "daemon_port": bus0.daemon_port, "simulator_port": bus0.simulator_port},
                "can1": {"type": "sim", "daemon_port": bus1.daemon_port, "simulator_port": bus1.simulator_port}
            }
        }),
    )?;
    let mut config = RunConfig::load(
        &root.join("config/emulator_milly_7dof_o6_gimbal.yaml"),
        Some(&deployment),
    )?;
    config.settings.pose.listen.set_port(0);
    left.set_read_timeout(Some(Duration::from_millis(20)))?;
    right.set_read_timeout(Some(Duration::from_millis(500)))?;
    let physics = std::thread::spawn(move || run(config, Some(Duration::from_secs(1))));
    let frame = |data: &[u8]| StandardFrame::new(id, data).unwrap();
    // Wait for the model to open its endpoints.
    let ready = loop {
        left.send_standard(frame(&[0x01]))?;
        match left.recv_wire_timestamped() {
            Ok((WireFrame::Standard(reply), _)) => break Some(reply),
            Ok(_) => (),
            Err(e) if matches!(e.kind(), ErrorKind::TimedOut | ErrorKind::WouldBlock) => (),
            Err(e) => return Err(e.into()),
        }
        if physics.is_finished() {
            break None;
        }
    };
    let result = (|| -> Result<()> {
        left.set_read_timeout(Some(Duration::from_millis(500)))?;
        ensure!(
            ready == Some(frame(&[1, 0, 0, 0, 0, 0, 0])),
            "missing initial positions"
        );
        let target = [0x01, 255, 31, 0, 64, 128, 4];
        right.send_standard(frame(&target))?;
        // Incomplete writes leave the last measurement intact. A write has no reply.
        right.send_standard(frame(&[0x01, 99]))?;
        right.send_standard(frame(&[0x35]))?;
        assert_eq!(
            right.recv_wire_timestamped()?.0,
            WireFrame::Standard(frame(&[0x35, 0, 0, 0, 0, 0, 0]))
        );
        right.send_standard(frame(&[0x01]))?;
        assert_eq!(
            right.recv_wire_timestamped()?.0,
            WireFrame::Standard(frame(&target))
        );
        left.send_standard(frame(&[0x01]))?;
        assert_eq!(
            left.recv_wire_timestamped()?.0,
            WireFrame::Standard(frame(&[0x01, 0, 0, 0, 0, 0, 0]))
        );
        Ok(())
    })();
    physics.join().unwrap()?;
    result
}

#![cfg(unix)]

mod support;

use bello_pose_api::{WatchPoseRequest, pose_service_client::PoseServiceClient};
use bello_sim::{model::Hardware, runtime::RunConfig};
use robstride_protocol::{MotorParams, active_report_frame, parse_feedback};
use std::collections::BTreeMap;
use std::fs::File;
use std::io::{Read, Seek, Write};
use std::os::unix::fs::OpenOptionsExt;
use std::path::Path;
use std::process::{Child, Command};
use std::time::{Duration, Instant};

struct Process(Child);
impl Drop for Process {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

#[tokio::test]
async fn native_process_serves_can_serial_pose_and_exits_on_sigterm() {
    let profile = Path::new(env!("CARGO_MANIFEST_DIR")).join("config/emulator_mini.yaml");
    let config = RunConfig::load(&profile, None).unwrap();
    let model = &config.model;
    let hardware: Hardware = serde_yaml::from_reader(File::open(&model.hardware).unwrap()).unwrap();
    let first_bus = config.bus_interfaces.keys().next().unwrap();
    let bus = hardware
        .logical_buses
        .iter()
        .find(|b| &b.name == first_bus)
        .unwrap();
    let motor = hardware
        .motors
        .iter()
        .find(|m| &m.bus == first_bus)
        .unwrap();
    let params = MotorParams::for_model(&motor.model, motor.direction).unwrap();
    let endpoints = tempfile::tempdir().unwrap();
    let imu_link = endpoints.path().join("imu");
    let power_link = endpoints.path().join("power");
    let address = "127.0.0.1:23090";
    let mut yaml: serde_yaml::Value =
        serde_yaml::from_reader(File::open(&profile).unwrap()).unwrap();
    yaml["model"] = config.settings.model.to_string_lossy().into_owned().into();
    let mut deployment: serde_yaml::Value = serde_yaml::from_reader(
        File::open(
            Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../bello-hardwared/config/bello-mini-sim.yaml"),
        )
        .unwrap(),
    )
    .unwrap();
    deployment["description"] = model.hardware.to_string_lossy().into_owned().into();
    let mut clients = BTreeMap::new();
    for name in config.bus_interfaces.keys() {
        let (daemon_port, simulator_port) = match name.as_str() {
            "can0" => (23030, 23031),
            "can1" => (23032, 23033),
            "can2" => (23034, 23035),
            "can3" => (23036, 23037),
            _ => panic!("no fixture ports configured for {name}"),
        };
        let (bus, client) = support::open_bus(daemon_port, simulator_port).unwrap();
        deployment["bus_transports"][name.as_str()] = serde_yaml::to_value(serde_json::json!({
            "type": "sim", "daemon_port": bus.daemon_port,
            "simulator_port": bus.simulator_port
        }))
        .unwrap();
        clients.insert(name, client);
    }
    let mut deployment_file = tempfile::NamedTempFile::new().unwrap();
    serde_yaml::to_writer(&mut deployment_file, &deployment).unwrap();
    let socket = &clients[first_bus];
    socket.set_nonblocking(true).unwrap();
    yaml["imu"]["pty_link"] = serde_yaml::to_value(&imu_link).unwrap();
    yaml["power_board"]["pty_link"] = serde_yaml::to_value(&power_link).unwrap();
    yaml["pose"]["listen"] = address.into();
    #[cfg(target_os = "linux")]
    let recording = tempfile::tempdir().unwrap();
    #[cfg(target_os = "linux")]
    let video_path = {
        let video_path = recording.path().join("emulator.mp4");
        yaml["video"] = serde_yaml::to_value(serde_json::json!({
            "output": video_path, "width": 320, "height": 240, "fps": 20,
            "max_seconds": 10., "render_timeout_seconds": 15.,
            "camera": {"body": config.settings.pose.tracked_frame, "distance_m": 3.,
                "azimuth_degrees": 135., "elevation_degrees": -14.,
                "lookat_offset_m": [0., 0., 0.]}
        }))
        .unwrap();
        video_path
    };
    let mut file = tempfile::NamedTempFile::new().unwrap();
    serde_yaml::to_writer(&mut file, &yaml).unwrap();
    let operator = nix::pty::openpty(None, None).unwrap();
    let mut operator_input = File::from(operator.master);
    let mut process_log = tempfile::tempfile().unwrap();
    let mut process = Process(
        Command::new(env!("CARGO_BIN_EXE_bello-sim"))
            .args(["run", "--config"])
            .arg(file.path())
            .arg("--deployment")
            .arg(deployment_file.path())
            .stdin(File::from(operator.slave))
            .stderr(process_log.try_clone().unwrap())
            .spawn()
            .unwrap(),
    );
    let start = Instant::now();
    let mut client = loop {
        if let Some(status) = process.0.try_wait().unwrap() {
            process_log.rewind().unwrap();
            let log = std::io::read_to_string(&process_log).unwrap();
            panic!("emulator exited during startup ({status}): {log}");
        }
        assert!(
            start.elapsed() < Duration::from_secs(10),
            "pose startup timed out"
        );
        if let Ok(client) = PoseServiceClient::connect(format!("http://{address}")).await {
            break client;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    };
    let mut poses = client
        .watch_pose(WatchPoseRequest {
            reference_frame: config.settings.pose.reference_frame,
            tracked_frame: config.settings.pose.tracked_frame,
        })
        .await
        .unwrap()
        .into_inner();
    // Pose updates begin after the simulator opens its serial devices.
    tokio::time::timeout(Duration::from_secs(10), async {
        let first = poses.message().await.unwrap().unwrap();
        let next = poses.message().await.unwrap().unwrap();
        assert!(
            next.sequence > first.sequence && next.sample_monotonic_ns > first.sample_monotonic_ns
        );
    })
    .await
    .expect("waiting for the simulator to publish pose updates");
    let open_serial = |link: &Path| {
        assert!(link.is_symlink());
        File::options()
            .read(true)
            .write(true)
            .custom_flags(nix::libc::O_NOCTTY | nix::libc::O_NONBLOCK)
            .open(link)
            .unwrap()
    };
    let mut serial = open_serial(&imu_link);
    let mut power_peer = open_serial(&power_link);
    serial
        .write_all(b"<soc1><sof2><sog1><soa2><som0><sot0><sots1><sor5>")
        .unwrap();
    socket
        .send(active_report_frame(bus.host_id, motor.id, true))
        .unwrap();
    let mut feedback_count = 0;
    let mut power_parser = cog_protocol::Framer::default();
    let mut power_kinds = std::collections::BTreeSet::new();
    power_peer.write_all(b"sync\r\n").unwrap();
    let mut serial_bytes = Vec::new();
    let deadline = Instant::now() + Duration::from_secs(1);
    while Instant::now() < deadline {
        let mut bytes = [0; 4096];
        match power_peer.read(&mut bytes) {
            Ok(n) => {
                for &byte in &bytes[..n] {
                    if let Some(frame) = power_parser.push(byte, cog_protocol::Profile::Agx) {
                        power_kinds.insert(frame.unwrap().kind);
                    }
                }
            }
            Err(e) => assert_eq!(e.kind(), std::io::ErrorKind::WouldBlock),
        }
        match serial.read(&mut bytes) {
            Ok(n) => serial_bytes.extend_from_slice(&bytes[..n]),
            Err(e) => assert_eq!(e.kind(), std::io::ErrorKind::WouldBlock),
        }
        loop {
            match socket.recv() {
                Ok(frame) => {
                    if let Some(feedback) = parse_feedback(&frame, params) {
                        assert_eq!(feedback.motor_id, motor.id);
                        assert_eq!(feedback.mode_status, 0);
                        assert!(feedback.position.is_finite());
                        feedback_count += 1;
                    }
                }
                Err(e) => {
                    assert_eq!(e.kind(), std::io::ErrorKind::WouldBlock);
                    break;
                }
            }
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert!(feedback_count > 10, "missing active CAN feedback");
    assert_eq!(power_kinds, [1, 2, 3, 5, 6, 7, 8].into_iter().collect());
    let text = std::str::from_utf8(&serial_bytes).unwrap();
    assert!(text.contains("<ok>"));
    let records: Vec<_> = text
        .lines()
        .filter_map(|line| line.find('*').map(|i| &line[i + 1..]))
        .collect();
    assert!(records.len() > 20, "missing EBIMU samples");
    for line in records.iter().take(20) {
        assert_eq!(
            line.split(',').filter(|v| v.parse::<f64>().is_ok()).count(),
            11
        );
    }
    {
        // Both lines arrive together: stdio prefetch must not swallow the reset.
        operator_input.write_all(b"\n\n").unwrap();
        tokio::time::sleep(Duration::from_millis(100)).await;
        process_log.rewind().unwrap();
        let mut text = String::new();
        process_log.read_to_string(&mut text).unwrap();
        assert!(text.contains("Torso guide released."), "{text}");
        assert!(
            text.contains("Torso guide reset; motors disarmed."),
            "{text}"
        );
        operator_input.write_all(b"\n").unwrap();
        tokio::time::sleep(Duration::from_millis(200)).await;
    }
    nix::sys::signal::kill(
        nix::unistd::Pid::from_raw(process.0.id() as i32),
        nix::sys::signal::Signal::SIGTERM,
    )
    .unwrap();
    let start = Instant::now();
    loop {
        if let Some(status) = process.0.try_wait().unwrap() {
            process_log.rewind().unwrap();
            let mut log = String::new();
            process_log.read_to_string(&mut log).unwrap();
            assert!(status.success(), "{log}");
            for link in [&imu_link, &power_link] {
                assert_eq!(
                    link.symlink_metadata().unwrap_err().kind(),
                    std::io::ErrorKind::NotFound
                );
            }
            #[cfg(target_os = "linux")]
            {
                assert!(log.contains("llvmpipe"), "{log}");
                assert!(video_path.metadata().unwrap().len() > 1000);
                if let Ok(directory) = std::env::var("BELLO_TEST_VIDEO_ARTIFACT_DIR") {
                    std::fs::create_dir_all(&directory).unwrap();
                    std::fs::copy(
                        &video_path,
                        std::path::Path::new(&directory).join("emulator.mp4"),
                    )
                    .unwrap();
                }
            }
            break;
        }
        assert!(
            start.elapsed() < Duration::from_secs(20),
            "native emulator did not exit"
        );
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
}

use super::*;
use crate::support::process::ManagedProcess;
use anyhow::Context;
use bello_hardware_api::GetStateFrameResponse;
use bello_hardware_client::{
    Error, Maintenance, MotorConfigurationKind as Kind, MotorConfigurationPhase as Phase,
    MotorConfigurationStatus, Robot,
};

async fn wait_phase(
    api: &Maintenance,
    id: &str,
    wanted: Phase,
) -> Result<MotorConfigurationStatus> {
    timeout(Duration::from_secs(15), async {
        loop {
            let job = api.status(id).await?;
            if job.phase() == wanted {
                return Ok(job);
            }
            anyhow::ensure!(
                matches!(
                    job.phase(),
                    Phase::Preparing | Phase::Ready | Phase::Writing
                ),
                "unexpected configuration result {job:?}"
            );
            sleep(Duration::from_millis(10)).await;
        }
    })
    .await?
}

async fn wait_for_versions(client: &HardwareClient, target: &str) -> Result<()> {
    timeout(Duration::from_secs(8), async {
        loop {
            let inventory = inventory(client).await?;
            let version = |name| {
                inventory
                    .motors
                    .iter()
                    .find(|motor| motor.name == name)
                    .and_then(|motor| motor.firmware_version.as_deref())
            };
            if version("e2e_motor_1") == Some(target) && version("e2e_motor_2") == Some("0.3.0.1") {
                return anyhow::Ok(());
            }
            sleep(Duration::from_millis(20)).await;
        }
    })
    .await?
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn re_zero_and_update_with_another_group_on_the_bus() -> Result<()> {
    let ports = sim::ports(sim::bus(22061, 22062));
    let directory = tempfile::tempdir()?;
    let deployment = directory.path().join("hardwared.yaml");
    let emulator_config = directory.path().join("emulator.yaml");
    let grpc = support::config::loopback(22060);
    support::config::write_hardwared_with_grpc(
        &deployment,
        &format!("{{ type: sim, {ports} }}"),
        &format!("  listen: [{{ type: tcp, address: {grpc} }}]"),
        100.0,
    )?;
    let description = directory.path().join("e2e-hardware.yaml");
    let mut yaml: serde_yaml::Value = serde_yaml::from_reader(fs::File::open(&description)?)?;
    let groups = yaml["motor_groups"].as_sequence_mut().unwrap();
    let mut peer = groups[0].clone();
    groups[0]["motors"] = serde_yaml::to_value(["e2e_motor_1"])?;
    peer["name"] = "peer".into();
    peer["motors"] = serde_yaml::to_value(["e2e_motor_2"])?;
    groups.push(peer);
    fs::write(description, serde_yaml::to_string(&yaml)?)?;
    let mut yaml: serde_yaml::Value = serde_yaml::from_reader(fs::File::open(&deployment)?)?;
    yaml["enabled_groups"] = serde_yaml::to_value(["e2e_group", "peer"])?;
    fs::write(&deployment, serde_yaml::to_string(&yaml)?)?;
    let mut yaml: serde_yaml::Value =
        serde_yaml::from_str(&support::config::emulator(&format!("{{ {ports} }}")))?;
    yaml["actuators"][0]["initial_position"] = 0.4.into();
    fs::write(&emulator_config, serde_yaml::to_string(&yaml)?)?;

    let mut emulator = ManagedProcess::spawn(
        "emulator",
        env!("CARGO_BIN_EXE_robstride-emulator-e2e-fixture"),
        [&emulator_config],
    )?;
    let mut daemon = ManagedProcess::spawn(
        "hardwared",
        env!("CARGO_BIN_EXE_hardwared-e2e-fixture"),
        [&deployment],
    )?;
    let endpoint = format!("http://{grpc}");
    let deadline = Duration::from_secs(8);
    let client =
        support::scenario::connect(&endpoint, deadline, &mut daemon, &mut emulator).await?;
    support::scenario::wait_for_motors_online(&client, deadline, &mut daemon, &mut emulator)
        .await?;
    let mut api = Robot::connect(&endpoint).await?.maintenance();
    let group_id = inventory(&client)
        .await?
        .groups
        .into_iter()
        .find(|g| g.name == "e2e_group")
        .context("missing e2e_group")?
        .group_id;
    let position_is = |frame: &GetStateFrameResponse, position: f64| {
        frame
            .groups
            .iter()
            .find(|g| g.group_id == group_id)
            .and_then(|g| g.motors.first())
            .is_some_and(|m| (m.position - position).abs() < 0.02)
    };
    wait_for_frame(&client, |f| position_is(f, 0.4)).await?;
    wait_for_versions(&client, "0.3.0.1").await?;
    let robot = Robot::connect(&endpoint).await?;
    let peer = robot.group(Some("peer"))?;
    let peer_lease = peer.acquire_control("operator").await?;
    assert!(matches!(
        api.prepare("e2e_motor_1", Kind::Zero).await,
        Err(Error::PreconditionFailed(_))
    ));
    peer_lease.release().await?;
    let mut uuid = Vec::new();
    for (kind, cancel) in [
        (Kind::Zero, true),
        (Kind::Zero, false),
        (Kind::Firmware, false),
        (Kind::Zero, true),
    ] {
        let id = api.prepare("e2e_motor_1", kind).await?;
        let reviewed = wait_phase(&api, &id, Phase::Ready).await?;
        assert!(
            inventory(&client)
                .await?
                .groups
                .iter()
                .all(|g| g.state == GroupState::Configuring as i32)
        );
        assert!(peer.acquire_control("other").await.is_err());
        if uuid.is_empty() {
            uuid.clone_from(&reviewed.motor_uuid);
        }
        assert_eq!(reviewed.motor_uuid, uuid);
        if cancel {
            api.cancel(&id).await?;
            wait_phase(&api, &id, Phase::Cancelled).await?;
            if reviewed.current_version == "0.3.0.1" {
                wait_for_frame(&client, |f| position_is(f, 0.4)).await?;
            } else {
                assert_eq!(reviewed.current_version, "0.3.0.2");
            }
        } else {
            api.commit(&id).await?;
            drop(api);
            api = Robot::connect(&endpoint).await?.maintenance();
            let job = wait_phase(&api, &id, Phase::Succeeded).await?;
            api.commit(&id).await?;
            if kind == Kind::Firmware {
                wait_for_versions(&client, "0.3.0.2").await?;
                assert_eq!(job.current_version, "0.3.0.1");
                assert_eq!(job.target_version.as_deref(), Some("0.3.0.2"));
            }
            wait_for_frame(&client, |f| position_is(f, 0.0)).await?;
        }
        assert!(
            inventory(&client)
                .await?
                .groups
                .iter()
                .all(|g| g.state == GroupState::Idle as i32)
        );
    }
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn lost_readback_faults_the_group_until_the_operator_recovers_it() -> Result<()> {
    let host = sim::bus(22071, 22072);
    let peer = sim::bus(22073, 22074);
    let host_socket = host.open_simulator()?;
    let peer_socket = peer.open_daemon()?;
    host_socket.set_nonblocking(true)?;
    peer_socket.set_nonblocking(true)?;
    let (reconnect, reconnected) = tokio::sync::watch::channel(false);
    let bridge = tokio::spawn(async move {
        let mut zero_sent = false;
        loop {
            while let Ok(frame) = host_socket.recv() {
                zero_sent |= frame.id >> 24 == 6;
                peer_socket.send(frame).unwrap();
            }
            while let Ok(frame) = peer_socket.recv() {
                if !zero_sent || *reconnected.borrow() {
                    host_socket.send(frame).unwrap();
                }
            }
            sleep(Duration::from_millis(1)).await;
        }
    });

    let (_directory, endpoint, mut daemon, mut emulator) =
        spawn_pair_with_config(22070, host, peer, |_| Ok(()))?;
    let deadline = Duration::from_secs(8);
    let client =
        support::scenario::connect(&endpoint, deadline, &mut daemon, &mut emulator).await?;
    support::scenario::wait_for_motors_online(&client, deadline, &mut daemon, &mut emulator)
        .await?;
    let api = Robot::connect(endpoint).await?.maintenance();
    let id = api.prepare("e2e_motor_1", Kind::Zero).await?;
    wait_phase(&api, &id, Phase::Ready).await?;
    api.commit(&id).await?;
    wait_phase(&api, &id, Phase::Unverified).await?;
    assert_eq!(
        inventory(&client).await?.groups[0].state,
        GroupState::Fault as i32
    );

    let lease = acquire(&client, "e2e_group", "operator", 20000).await?;
    assert!(enable(&client, &lease).await.is_err());
    assert_eq!(recover(&client, &lease).await?, GroupState::Fault);
    reconnect.send(true)?;
    support::scenario::wait_for_motors_online(&client, deadline, &mut daemon, &mut emulator)
        .await?;
    assert_eq!(recover(&client, &lease).await?, GroupState::Idle);
    assert_eq!(api.status(&id).await?.phase(), Phase::Unverified);
    bridge.abort();
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn verified_flash_preserves_its_result_when_a_milly_peer_stops_reporting() -> Result<()> {
    let host = sim::bus(22081, 22082);
    let peer = sim::bus(22083, 22084);
    let host_socket = host.open_simulator()?;
    let peer_socket = peer.open_daemon()?;
    host_socket.set_nonblocking(true)?;
    peer_socket.set_nonblocking(true)?;
    let bridge = tokio::spawn(async move {
        let mut gripper_silent = false;
        loop {
            while let Ok(frame) = host_socket.recv() {
                // Disconnect the gripper when joint_2 finishes its transfer.
                gripper_silent |= frame.id >> 24 == 14 && frame.id as u8 == 2;
                peer_socket.send(frame).unwrap();
            }
            while let Ok(frame) = peer_socket.recv() {
                if !gripper_silent || (frame.id >> 8) as u8 != 7 {
                    host_socket.send(frame).unwrap();
                }
            }
            sleep(Duration::from_millis(1)).await;
        }
    });

    let directory = tempfile::tempdir()?;
    let deployment = directory.path().join("hardwared.yaml");
    let simulator = directory.path().join("emulator.yaml");
    let grpc = support::config::loopback(22080);
    let description = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../descriptions/milly/hardware.yaml"
    );
    fs::write(
        &deployment,
        format!(
            "description: {description}\ngrpc:\n  listen: [{{type: tcp, address: '{grpc}'}}]\nbus_transports:\n  can0: {{type: sim, {}}}\nenabled_groups: [arm]\n",
            sim::ports(host)
        ),
    )?;
    let actuators = include_str!("../../../motor-emulator/config/milly-vcan.yaml");
    fs::write(
        &simulator,
        actuators.replace(
            "interface: vcan0",
            &format!("interface: {{ {} }}", sim::ports(peer)),
        ),
    )?;
    let mut daemon = ManagedProcess::spawn(
        "hardwared",
        env!("CARGO_BIN_EXE_hardwared-e2e-fixture"),
        [&deployment],
    )?;
    let mut emulator = ManagedProcess::spawn(
        "emulator",
        env!("CARGO_BIN_EXE_robstride-emulator-e2e-fixture"),
        [&simulator],
    )?;
    let endpoint = format!("http://{grpc}");
    let client = support::scenario::connect(
        &endpoint,
        Duration::from_secs(5),
        &mut daemon,
        &mut emulator,
    )
    .await?;
    let api = Robot::connect(endpoint).await?.maintenance();

    for (motor, version, expected_state) in [
        ("joint_1", "0.6.0.2", GroupState::Idle),
        ("joint_2", "0.3.0.2", GroupState::Fault),
    ] {
        let id = api.prepare(motor, Kind::Firmware).await?;
        wait_phase(&api, &id, Phase::Ready).await?;
        api.commit(&id).await?;
        let result = wait_phase(&api, &id, Phase::Succeeded).await?;
        let inventory = inventory(&client).await?;
        assert_eq!(
            inventory.groups[0].state, expected_state as i32,
            "{}",
            result.detail
        );
        assert_eq!(
            inventory
                .motors
                .iter()
                .find(|m| m.name == motor)
                .unwrap()
                .firmware_version
                .as_deref(),
            Some(version)
        );
        if expected_state == GroupState::Fault {
            assert!(
                result.detail.contains("gripper") && result.detail.contains("feedback"),
                "{}",
                result.detail
            );
        } else {
            assert!(result.detail.is_empty(), "{}", result.detail);
        }
    }
    bridge.abort();
    Ok(())
}

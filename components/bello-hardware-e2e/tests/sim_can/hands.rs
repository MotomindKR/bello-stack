use std::io::ErrorKind;
use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};

use anyhow::{Context, Result, ensure};
use bello_hardware_api::{
    self as api, GetStateFrameRequest, GroupCause, GroupState, MotorCommand,
    SetHandPositionsRequest, hand_service_client::HandServiceClient,
};
use bello_sim_can::{SimBus, SimSocket, StandardFrame, WireFrame};
use robstride_emulator::emulator::Emulator;
use tokio::sync::{Notify, mpsc, watch};
use tokio::task::JoinSet;
use tokio::time::{sleep, timeout};

use crate::{
    sim,
    support::{
        config,
        process::ManagedProcess,
        scenario::{self, CommandStream, HardwareClient, wait_for_hand},
    },
};

async fn emulate(
    socket: SimSocket,
    mut arm: Emulator,
    id: u16,
    measured: u8,
    faults: watch::Receiver<Option<[u8; 6]>>,
    fault_poll: Arc<Notify>,
    targets: mpsc::UnboundedSender<(u16, Vec<u8>)>,
) -> Result<()> {
    socket.set_nonblocking(true)?;
    let mut last = Instant::now();
    let mut pending_reply = None;
    loop {
        loop {
            match socket.recv_wire_timestamped() {
                Ok((WireFrame::Extended(frame), _)) => arm.handle(frame),
                Ok((WireFrame::Standard(frame), _)) if frame.id() == id => {
                    let Some(faults) = *faults.borrow() else {
                        continue;
                    };
                    match frame.data() {
                        [register @ (0x01 | 0x35)] => {
                            ensure!(
                                pending_reply.is_none(),
                                "hand {id:#x} polled before replying"
                            );
                            let mut data = [*register; 7];
                            let values = if *register == 0x01 {
                                [measured; 6]
                            } else {
                                fault_poll.notify_waiters();
                                faults
                            };
                            data[1..].copy_from_slice(&values);
                            pending_reply =
                                Some((Instant::now() + Duration::from_millis(135), data));
                        }
                        [1, values @ ..] if values.len() == 6 => {
                            targets.send((id, values.to_vec()))?;
                        }
                        _ => (),
                    }
                }
                Ok(_) => (),
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(e) => return Err(e.into()),
            }
        }
        let now = Instant::now();
        if let Some((due, data)) = pending_reply
            && now >= due
        {
            socket.send_standard(StandardFrame::new(id, &data).unwrap())?;
            pending_reply = None;
        }
        for feedback in arm.advance(now - last) {
            socket.send(feedback.frame)?;
        }
        last = now;
        sleep(Duration::from_millis(1)).await;
    }
}

async fn expect_hand_fault(client: &HardwareClient, cause: GroupCause) -> Result<()> {
    let frame = scenario::poll_until(Duration::from_secs(2), async || {
        let frame = client
            .clone()
            .get_state_frame(GetStateFrameRequest::default())
            .await?
            .into_inner();
        Ok((frame.groups[0].state() == GroupState::Fault).then_some(frame))
    })
    .await
    .with_context(|| format!("waiting for dual_arm to fault with {cause:?}"))?;
    let group = &frame.groups[0];
    assert_eq!(group.cause(), cause, "{}", group.detail);
    assert!(
        group.detail.contains("right") && group.detail.contains("hand"),
        "{}",
        group.detail
    );
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn delayed_hand_feedback_supports_control_and_distinguishes_loss_from_motor_faults()
-> Result<()> {
    let ports: [String; 2] = sim::available_ports()?;
    let description = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../descriptions/milly-7dof-o6/hardware.yaml");
    let dir = tempfile::tempdir()?;
    let deployment = dir.path().join("hardwared.yaml");
    let socket = dir.path().join("hardwared.sock");
    std::fs::write(
        &deployment,
        format!(
            "description: {}\nhand_mode: control\ngrpc:\n  listen: [{{type: unix, path: {}}}]\n  maximum_lease_ms: 30000\nbus_transports:\n  can0: {{type: sim, {}}}\n  can1: {{type: sim, {}}}\nenabled_groups: [dual_arm]\n",
            description.display(),
            socket.display(),
            ports[0],
            ports[1]
        ),
    )?;
    let (targets, mut sent) = mpsc::unbounded_channel();
    let (right_hand, right_faults) = watch::channel(Some([0; 6]));
    let fault_polls = [Arc::new(Notify::new()), Arc::new(Notify::new())];
    let mut peers = JoinSet::new();
    for (index, id, measured, faults) in [
        (0, 0x28, 31, watch::channel(Some([0; 6])).1),
        (1, 0x27, 72, right_faults),
    ] {
        let bus: SimBus = serde_yaml::from_str(&format!("{{ {} }}", ports[index]))?;
        let arm = config::milly_emulator(&description, &format!("can{index}"), &ports[index])?;
        peers.spawn(emulate(
            bus.open_simulator()?,
            arm,
            id,
            measured,
            faults,
            fault_polls[index].clone(),
            targets.clone(),
        ));
    }
    let mut daemon = ManagedProcess::spawn(
        "hardwared",
        env!("CARGO_BIN_EXE_hardwared-e2e-fixture"),
        [&deployment],
    )?;
    let endpoint = format!("unix://{}", socket.display());
    let startup = Duration::from_secs(8);
    let client = scenario::poll_until(startup, async || {
        daemon.ensure_running()?;
        Ok(HardwareClient::connect(endpoint.clone()).await.ok())
    })
    .await
    .context("connecting to hardwared")?;
    let mut hands = HandServiceClient::connect(endpoint).await?;
    let inventory = scenario::poll_until(startup, async || {
        let inventory = scenario::inventory(&client).await?;
        let online = inventory.motors.iter().all(|m| {
            m.status
                .as_ref()
                .is_some_and(|s| s.state() == api::DeviceState::Online)
        });
        Ok(online.then_some(inventory))
    })
    .await
    .context("waiting for arm motors to come online")?;
    assert_eq!(inventory.motors.len(), 14);
    assert_eq!(inventory.hands.len(), 2);
    let feedback_timeout = Duration::from_secs(4);
    for (info, (name, measured)) in inventory.hands.iter().zip([("left", 31), ("right", 72)]) {
        assert_eq!(info.name, name);
        assert_eq!(info.axes.len(), 6);
        assert_eq!(info.mode(), api::HandMode::Control);
        let state = wait_for_hand(&mut hands, name, false, feedback_timeout).await?;
        let pos = state.positions.unwrap();
        assert_eq!(pos.values, vec![measured; 6]);
        assert_eq!(state.faults.unwrap().values, vec![0; 6]);
        assert!(pos.received_monotonic_ns <= state.captured_monotonic_ns);
    }
    let group = "dual_arm";
    let lease = scenario::acquire(&client, group, "hand-test", 30000).await?;
    let target = |value| SetHandPositionsRequest {
        name: "right".into(),
        lease_token: lease.token.clone(),
        positions: vec![value; 6],
        valid_for_ms: 200,
    };
    assert!(hands.set_hand_positions(target(91)).await.is_err());
    scenario::enable(&client, &lease).await?;
    let commands: Vec<_> = inventory
        .motors
        .iter()
        .map(|motor| MotorCommand {
            motor_name: motor.name.clone(),
            ..Default::default()
        })
        .collect();
    scenario::start_control(&client, &lease, 100, commands.clone()).await?;
    let stream = CommandStream::with_commands(&client, &lease, commands.clone()).await?;
    let unowned = SetHandPositionsRequest {
        lease_token: "aaaaaaaa-aaaa-aaaa-aaaa-aaaaaaaaaaaa".into(),
        ..target(150)
    };
    assert_eq!(
        hands.set_hand_positions(unowned).await.unwrap_err().code(),
        tonic::Code::PermissionDenied
    );
    let mut send_and_observe = async |hands: &mut HandServiceClient<_>, value| -> Result<()> {
        timeout(Duration::from_secs(2), fault_polls[1].notified()).await?;
        hands.set_hand_positions(target(value)).await?;
        assert_eq!(
            timeout(Duration::from_secs(2), sent.recv()).await?,
            Some((0x27, vec![value; 6]))
        );
        Ok(())
    };
    send_and_observe(&mut hands, 91).await?;
    sleep(Duration::from_secs(1)).await;
    assert_eq!(
        scenario::inventory(&client).await?.groups[0].state(),
        GroupState::Running
    );
    right_hand.send(None)?;
    wait_for_hand(&mut hands, "right", true, feedback_timeout).await?;
    expect_hand_fault(&client, GroupCause::StaleFeedback).await?;
    drop(stream);
    right_hand.send(Some([0; 6]))?;
    wait_for_hand(&mut hands, "right", false, feedback_timeout).await?;
    assert_eq!(
        scenario::inventory(&client).await?.groups[0].state(),
        GroupState::Fault
    );
    assert!(hands.set_hand_positions(target(40)).await.is_err());
    scenario::recover(&client, &lease).await?;
    scenario::enable(&client, &lease).await?;
    scenario::start_control(&client, &lease, 100, commands.clone()).await?;
    let _stream = CommandStream::with_commands(&client, &lease, commands).await?;
    send_and_observe(&mut hands, 49).await?;
    let faults = [0, 0, 1, 0, 0, 0];
    right_hand.send(Some(faults))?;
    expect_hand_fault(&client, GroupCause::ReportedMotorFault).await?;
    let state = wait_for_hand(&mut hands, "right", false, feedback_timeout).await?;
    assert_eq!(state.faults.unwrap().values, faults);
    Ok(())
}

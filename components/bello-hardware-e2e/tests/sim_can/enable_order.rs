use std::io::ErrorKind;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use bello_hardware_api::GroupState;
use bello_sim_can::SimSocket;
use robstride_emulator::config::{Config, FaultAction, ScheduledEvent};
use robstride_emulator::emulator::Emulator;
use robstride_protocol::{Frame, Request, parse_request};
use tokio::time::sleep;

use crate::{
    sim,
    support::{
        config,
        process::ManagedProcess,
        scenario::{self, HardwareClient},
    },
};

// Longer than the 2 ms report period, so each motor still has a report from
// before its enable waiting for the bus when the enable reply is queued.
const BUS_BUSY: Duration = Duration::from_millis(5);

#[tokio::test]
async fn enable_survives_a_report_queued_before_the_enable_reply() -> Result<()> {
    let bus = sim::bus(22501, 22502);
    let directory = tempfile::tempdir()?;
    let deployment = directory.path().join("hardwared.yaml");
    let listen = config::loopback(22500);
    config::write_hardwared_with_grpc(
        &deployment,
        &format!("{{ type: sim, {} }}", sim::ports(bus)),
        &format!("  listen: [{{ type: tcp, address: {listen} }}]\n  maximum_lease_ms: 30000"),
        250.0,
    )?;
    let mut emulator = Config::parse(&config::emulator(&format!("{{ {} }}", sim::ports(bus))))?;
    emulator.events = [1, 2]
        .map(|actuator_id| ScheduledEvent {
            at_ms: 0,
            actuator_id,
            action: FaultAction::SetFeedbackDelay {
                delay_ms: BUS_BUSY.as_millis() as u64,
            },
        })
        .into();
    let emulator = Emulator::new(emulator)?;
    let socket = bus.open_simulator()?;
    let stop = Arc::new(AtomicBool::new(false));
    let peer = thread::spawn({
        let stop = stop.clone();
        move || emulate(&socket, emulator, &stop)
    });
    let mut hardwared = ManagedProcess::spawn(
        "hardwared",
        env!("CARGO_BIN_EXE_hardwared-e2e-fixture"),
        [&deployment],
    )?;
    let result = enable_and_stay_damped(&mut hardwared, &format!("http://{listen}")).await;
    stop.store(true, Ordering::Release);
    peer.join().expect("emulator thread panicked")?;
    result
}

async fn enable_and_stay_damped(hardwared: &mut ManagedProcess, endpoint: &str) -> Result<()> {
    let wait = Duration::from_secs(4);
    let client = scenario::poll_until(wait, async || {
        hardwared.ensure_running()?;
        Ok(HardwareClient::connect(endpoint.to_owned()).await.ok())
    })
    .await?;
    scenario::poll_until(wait, async || {
        Ok(scenario::motors_online(&client).await?.then_some(()))
    })
    .await
    .context("waiting for both motors")?;
    let lease = scenario::acquire(&client, "e2e_group", "enable-order", 10_000).await?;
    scenario::enable(&client, &lease).await?;
    assert_damped(&client).await?;
    sleep(Duration::from_millis(200)).await;
    assert_damped(&client).await
}

async fn assert_damped(client: &HardwareClient) -> Result<()> {
    let request = scenario::state_frame_request(client).await?;
    let frame = client.clone().get_state_frame(request).await?.into_inner();
    let group = &frame.groups[0];
    assert_eq!(group.state(), GroupState::Damped, "{}", group.detail);
    Ok(())
}

fn emulate(socket: &SimSocket, mut emulator: Emulator, stop: &AtomicBool) -> Result<()> {
    socket.set_read_timeout(Some(Duration::from_millis(1)))?;
    let send = |frames: Vec<Frame>| frames.into_iter().try_for_each(|frame| socket.send(frame));
    let mut last = Instant::now();
    while !stop.load(Ordering::Acquire) {
        match socket.recv() {
            Ok(frame) => {
                let enable = matches!(parse_request(&frame), Some(Request::Enable { .. }));
                emulator.handle(frame);
                if enable {
                    // Keep the bus busy until the enable reply and the queued report are both due.
                    send(emulator.advance(Duration::ZERO))?;
                    send(emulator.advance(BUS_BUSY))?;
                }
            }
            Err(error) if matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {}
            Err(error) => return Err(error.into()),
        }
        let now = Instant::now();
        send(emulator.advance(now - last))?;
        last = now;
    }
    Ok(())
}

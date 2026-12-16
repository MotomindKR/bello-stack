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
use robstride_protocol::{Frame, MotorParams, Request, parse_feedback, parse_request};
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
// The daemon hears nothing for this long after the stale reports. That is five
// ticks of the 250 Hz group, and well inside the 100 ms feedback timeout.
const QUIET: Duration = Duration::from_millis(20);

/// When the reports that each motor built before its enable reach the daemon.
#[derive(Clone, Copy, PartialEq)]
enum StaleReports {
    /// Right after the enable reply, while the daemon waits for operating feedback.
    AfterEnableReply,
    /// After the group is damped. The daemon then hears nothing for `QUIET`.
    AfterDamped,
}

#[tokio::test]
async fn enable_survives_a_report_queued_before_the_enable_reply() -> Result<()> {
    enable_and_stay_damped(22500, StaleReports::AfterEnableReply).await
}

#[tokio::test]
async fn damped_group_survives_a_report_queued_before_the_enable_reply() -> Result<()> {
    enable_and_stay_damped(22510, StaleReports::AfterDamped).await
}

async fn enable_and_stay_damped(port: u16, stale_reports: StaleReports) -> Result<()> {
    let bus = sim::bus(port + 1, port + 2);
    let directory = tempfile::tempdir()?;
    let deployment = directory.path().join("hardwared.yaml");
    let listen = config::loopback(port);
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
    let damped = Arc::new(AtomicBool::new(false));
    let stop = Arc::new(AtomicBool::new(false));
    let peer = thread::spawn({
        let damped = damped.clone();
        let stop = stop.clone();
        move || emulate(&socket, emulator, stale_reports, &damped, &stop)
    });
    let mut hardwared = ManagedProcess::spawn(
        "hardwared",
        env!("CARGO_BIN_EXE_hardwared-e2e-fixture"),
        [&deployment],
    )?;
    let result = stay_damped(&mut hardwared, &format!("http://{listen}"), &damped).await;
    stop.store(true, Ordering::Release);
    peer.join().expect("emulator thread panicked")?;
    result
}

async fn stay_damped(
    hardwared: &mut ManagedProcess,
    endpoint: &str,
    damped: &AtomicBool,
) -> Result<()> {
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
    damped.store(true, Ordering::Release);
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

fn emulate(
    socket: &SimSocket,
    mut emulator: Emulator,
    stale_reports: StaleReports,
    damped: &AtomicBool,
    stop: &AtomicBool,
) -> Result<()> {
    socket.set_read_timeout(Some(Duration::from_millis(1)))?;
    let mut bus = Bus {
        socket,
        hold: Hold::Nothing,
    };
    let mut damped_at = None;
    let mut last = Instant::now();
    while !stop.load(Ordering::Acquire) {
        match socket.recv() {
            Ok(frame) => {
                let enable = matches!(parse_request(&frame), Some(Request::Enable { .. }));
                emulator.handle(frame);
                if enable {
                    if stale_reports == StaleReports::AfterDamped
                        && matches!(bus.hold, Hold::Nothing)
                        && damped_at.is_none()
                    {
                        bus.hold = Hold::Reports(Vec::new());
                    }
                    // Keep the bus busy until the enable reply and the queued report are both due.
                    bus.send(emulator.advance(Duration::ZERO))?;
                    bus.send(emulator.advance(BUS_BUSY))?;
                }
            }
            Err(error) if matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {}
            Err(error) => return Err(error.into()),
        }
        let now = Instant::now();
        bus.send(emulator.advance(now - last))?;
        last = now;
        if damped.load(Ordering::Acquire) {
            // The replies to the damping commands leave within BUS_BUSY, so the
            // reports built before enable arrive after them.
            let since_damped = now - *damped_at.get_or_insert(now);
            bus.hold = match std::mem::replace(&mut bus.hold, Hold::Nothing) {
                Hold::Reports(held) if since_damped >= BUS_BUSY => {
                    let params = MotorParams::for_model("RS_03", 1).context("RS_03 parameters")?;
                    let (stale, rest) = held.into_iter().partition::<Vec<_>, _>(|report| {
                        parse_feedback(report, params).is_some_and(|report| report.mode_status != 2)
                    });
                    bus.send(stale)?;
                    Hold::Everything(rest)
                }
                Hold::Everything(held) if since_damped >= BUS_BUSY + QUIET => {
                    bus.send(held)?;
                    Hold::Nothing
                }
                hold => hold,
            };
        }
    }
    Ok(())
}

/// Which frames the harness keeps from the daemon.
enum Hold {
    Nothing,
    /// Periodic reports, oldest first.
    Reports(Vec<Frame>),
    /// Every frame, oldest first.
    Everything(Vec<Frame>),
}

struct Bus<'a> {
    socket: &'a SimSocket,
    hold: Hold,
}

impl Bus<'_> {
    fn send(&mut self, frames: Vec<Frame>) -> Result<()> {
        for frame in frames {
            match &mut self.hold {
                Hold::Reports(held) if frame.id >> 24 == 24 => held.push(frame),
                Hold::Everything(held) => held.push(frame),
                _ => self.socket.send(frame)?,
            }
        }
        Ok(())
    }
}

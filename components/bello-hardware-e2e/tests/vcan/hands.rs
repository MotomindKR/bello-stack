use std::{fs::OpenOptions, io::Write};

use bello_hardware_api::{GetHandStateRequest, hand_service_client::HandServiceClient};
use socketcan::{SocketOptions, StandardId};

use super::*;

const HOST: &str = "o6host0";
const PEER: &str = "o6peer0";
const POSITION: u8 = 0x01;
const FAULT: u8 = 0x35;

fn observe_requests() -> Result<CanSocket> {
    let socket = CanSocket::open(PEER)?;
    use socketcan::id::{CAN_EFF_FLAG, CAN_RTR_FLAG, CAN_SFF_MASK};
    let mask = CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_SFF_MASK;
    socket.set_filters(&[(0x27, mask), (0x28, mask)])?;
    socket.set_read_timeout(Duration::from_secs(2))?;
    Ok(socket)
}

fn send(socket: &CanSocket, id: u16, register: u8, value: u8) -> Result<()> {
    let id = StandardId::new(id).unwrap();
    let mut payload = [value; 7];
    payload[0] = register;
    socket.write_frame(&CanFrame::new(id, &payload).unwrap())?;
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[ignore = "requires an isolated Linux vxcan pair o6host0/o6peer0"]
async fn mixed_bus_accepts_only_polled_hand_replies_and_survives_hand_loss() -> Result<()> {
    require_vcan(HOST)?;
    require_vcan(PEER)?;
    let directory = tempfile::tempdir()?;
    let hardware = directory.path().join("hardwared.yaml");
    let motors = directory.path().join("emulator.yaml");
    let address = available_loopback_address()?;
    support::config::write_hardwared_with_control_rate(&hardware, HOST, address, 100.0)?;
    writeln!(
        OpenOptions::new().append(true).open(&hardware)?,
        "hand_mode: monitor"
    )?;
    let mut description = OpenOptions::new()
        .append(true)
        .open(directory.path().join("e2e-hardware.yaml"))?;
    description.write_all(
        b"
hands:
  - {name: left, model: linker_o6, group: e2e_group, bus: e2e_can, can_id: 0x28, palm_frame: second}
  - {name: right, model: linker_o6, group: e2e_group, bus: e2e_can, can_id: 0x27, palm_frame: tip}
",
    )?;
    fs::write(&motors, support::config::emulator(PEER))?;
    let mut emulator = ManagedProcess::spawn(
        "emulator",
        env!("CARGO_BIN_EXE_robstride-emulator-e2e-fixture"),
        [&motors],
    )?;
    let mut daemon = ManagedProcess::spawn(
        "hardwared",
        env!("CARGO_BIN_EXE_hardwared-e2e-fixture"),
        [&hardware],
    )?;
    let endpoint = format!("http://{address}");
    let client = support::scenario::connect(
        &endpoint,
        Duration::from_secs(5),
        &mut daemon,
        &mut emulator,
    )
    .await?;
    support::scenario::wait_for_motors_online(
        &client,
        Duration::from_secs(5),
        &mut daemon,
        &mut emulator,
    )
    .await?;
    let mut hands = HandServiceClient::connect(endpoint).await?;
    let query = |name: &str| GetHandStateRequest { name: name.into() };
    let local = CanSocket::open(HOST)?;

    let peer = observe_requests()?;
    let request = peer.read_frame().context("waiting for first poll")?;
    let [register @ (POSITION | FAULT)] = *request.data() else {
        bail!("expected O6 register read, got {request:?}")
    };
    let id = request.raw_id() as u16;
    send(&local, id, register, 0xcc)?;
    send(
        &peer,
        id,
        if register == POSITION {
            FAULT
        } else {
            POSITION
        },
        0xdd,
    )?;
    sleep(Duration::from_millis(80)).await;
    let side = if id == 0x28 { "left" } else { "right" };
    let empty = hands.get_hand_state(query(side)).await?.into_inner();
    assert!(
        empty.positions.is_none() && empty.faults.is_none(),
        "{empty:?}"
    );
    drop(peer);

    for positions in [11u8, 21] {
        let peer = observe_requests()?;
        let deadline = Instant::now() + Duration::from_secs(3);
        let mut fresh_sides = std::collections::HashSet::new();
        while fresh_sides.len() < 2 {
            anyhow::ensure!(Instant::now() < deadline, "hands failed to refresh");
            let frame = peer.read_frame().context("waiting for subsequent poll")?;
            let [register @ (POSITION | FAULT)] = *frame.data() else {
                bail!("unexpected hand write {frame:?}")
            };
            let id = frame.raw_id() as u16;
            let side = if id == 0x28 { "left" } else { "right" };
            let value = positions + u8::from(id == 0x27);
            send(
                &peer,
                id,
                register,
                if register == POSITION { value } else { 0 },
            )?;
            let state = hands.get_hand_state(query(side)).await?.into_inner();
            if let (Some(pos), Some(fault)) = (state.positions, state.faults)
                && !pos.stale
                && !fault.stale
                && pos.values == [value; 6]
                && fault.values == [0; 6]
            {
                assert!(pos.received_monotonic_ns > 0 && fault.received_monotonic_ns > 0);
                fresh_sides.insert(side);
            }
        }
        if positions == 11 {
            drop(peer);
            for side in ["left", "right"] {
                timeout(Duration::from_secs(2), async {
                    loop {
                        let state = hands.get_hand_state(query(side)).await?.into_inner();
                        if state.positions.is_some_and(|sample| sample.stale)
                            && state.faults.is_some_and(|sample| sample.stale)
                        {
                            return anyhow::Ok(());
                        }
                        sleep(Duration::from_millis(10)).await;
                    }
                })
                .await
                .with_context(|| format!("{side} hand feedback stayed fresh after disconnect"))??;
            }
            let inventory = support::scenario::inventory(&client).await?;
            assert!(
                inventory
                    .motors
                    .iter()
                    .all(|m| m.status.as_ref().unwrap().state()
                        == bello_hardware_api::DeviceState::Online)
            );
        }
    }
    Ok(())
}

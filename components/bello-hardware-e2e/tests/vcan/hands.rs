use std::{fs::OpenOptions, io::Write};

use bello_hardware_api::GetHandStateRequest;
use socketcan::StandardId;

use super::*;
use support::scenario;

const POSITION: u8 = 0x01;
const FAULT: u8 = 0x35;

fn read_hand_poll(socket: &CanSocket, deadline: Instant) -> Result<(u16, u8)> {
    while let Some(remaining) = deadline.checked_duration_since(Instant::now()) {
        let frame = socket.read_frame_timeout(remaining)?;
        let id = frame.id_word();
        if matches!(id, 0x27 | 0x28) {
            let [register @ (POSITION | FAULT)] = *frame.data() else {
                bail!("unexpected hand write {frame:?}")
            };
            return Ok((id as u16, register));
        }
    }
    bail!("timed out waiting for hand poll")
}

fn send(socket: &CanSocket, id: u16, register: u8, value: u8) -> Result<()> {
    let id = StandardId::new(id).unwrap();
    let mut payload = [value; 7];
    payload[0] = register;
    socket.write_frame(&CanFrame::new(id, &payload).unwrap())?;
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[ignore = "requires an isolated Linux vxcan pair"]
async fn mixed_bus_accepts_only_polled_hand_replies_and_survives_hand_loss() -> Result<()> {
    let host = std::env::var("BELLO_E2E_HAND_HOST").unwrap_or_else(|_| "o6host0".into());
    let peer_interface = std::env::var("BELLO_E2E_HAND_PEER").unwrap_or_else(|_| "o6peer0".into());
    require_vcan(&host)?;
    require_vcan(&peer_interface)?;
    let directory = tempfile::tempdir()?;
    let hardware = directory.path().join("hardwared.yaml");
    let motors = directory.path().join("emulator.yaml");
    let address = support::config::loopback(22330);
    support::config::write_hardwared_with_control_rate(&hardware, &host, address, 100.0)?;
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
    fs::write(&motors, support::config::emulator(&peer_interface))?;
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
    let deadline = Duration::from_secs(5);
    let mut client = scenario::connect(&endpoint, deadline, &mut daemon, &mut emulator).await?;
    scenario::wait_for_motors_online(&client, deadline, &mut daemon, &mut emulator).await?;
    let query = |name: &str| GetHandStateRequest { name: name.into() };
    let local = CanSocket::open(&host)?;

    let peer = CanSocket::open(&peer_interface)?;
    let (id, register) = read_hand_poll(&peer, Instant::now() + Duration::from_secs(2))?;
    send(&local, id, register, 0xcc)?;
    let other_register = if register == POSITION {
        FAULT
    } else {
        POSITION
    };
    send(&peer, id, other_register, 0xdd)?;
    sleep(Duration::from_millis(80)).await;
    let side = if id == 0x28 { "left" } else { "right" };
    let empty = client.get_hand_state(query(side)).await?.into_inner();
    assert!(
        empty.positions.is_none() && empty.faults.is_none(),
        "{empty:?}"
    );
    drop(peer);

    for positions in [11u8, 21] {
        let peer = CanSocket::open(&peer_interface)?;
        let deadline = Instant::now() + Duration::from_secs(3);
        let mut fresh_sides = std::collections::HashSet::new();
        while fresh_sides.len() < 2 {
            let (id, register) = read_hand_poll(&peer, deadline)?;
            let side = if id == 0x28 { "left" } else { "right" };
            let value = positions + u8::from(id == 0x27);
            send(
                &peer,
                id,
                register,
                if register == POSITION { value } else { 0 },
            )?;
            let state = client.get_hand_state(query(side)).await?.into_inner();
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
                scenario::wait_for_hand(&mut client, side, true, Duration::from_secs(2)).await?;
            }
            assert!(
                scenario::motors_online(&client).await?,
                "arm motors lost feedback"
            );
        }
    }
    Ok(())
}

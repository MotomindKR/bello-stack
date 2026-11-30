use super::{config, process::ManagedProcess, sim};
use anyhow::Result;
use bello_sim_can::SimBus;
use std::fs;

pub fn spawn_pair(
    grpc_port: u16,
    bus: SimBus,
) -> Result<(tempfile::TempDir, String, ManagedProcess, ManagedProcess)> {
    spawn_pair_with_config(grpc_port, bus, bus, |_| Ok(()))
}

pub fn spawn_pair_with_config(
    grpc_port: u16,
    bus: SimBus,
    emulator_bus: SimBus,
    configure: impl FnOnce(&std::path::Path) -> Result<()>,
) -> Result<(tempfile::TempDir, String, ManagedProcess, ManagedProcess)> {
    let directory = tempfile::tempdir()?;
    let deployment = directory.path().join("hardwared.yaml");
    let emulator_config = directory.path().join("emulator.yaml");
    let grpc = config::loopback(grpc_port);
    config::write_hardwared_with_grpc(
        &deployment,
        &format!("{{ type: sim, {} }}", sim::ports(bus)),
        &format!("  listen: [{{ type: tcp, address: {grpc} }}]\n  maximum_lease_ms: 30000"),
        250.0,
    )?;
    fs::write(
        &emulator_config,
        config::emulator(&format!("{{ {} }}", sim::ports(emulator_bus))),
    )?;
    configure(directory.path())?;
    let daemon = ManagedProcess::spawn(
        "hardwared",
        env!("CARGO_BIN_EXE_hardwared-e2e-fixture"),
        [&deployment],
    )?;
    let emulator = ManagedProcess::spawn(
        "emulator",
        env!("CARGO_BIN_EXE_robstride-emulator-e2e-fixture"),
        [&emulator_config],
    )?;
    Ok((directory, format!("http://{grpc}"), daemon, emulator))
}

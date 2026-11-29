use super::{config, process::ManagedProcess};
use anyhow::Result;
use std::{fs, net::TcpListener};

pub fn spawn_pair_with_config(
    ports: &str,
    emulator_ports: &str,
    configure: impl FnOnce(&std::path::Path) -> Result<()>,
) -> Result<(tempfile::TempDir, String, ManagedProcess, ManagedProcess)> {
    let directory = tempfile::tempdir()?;
    let deployment = directory.path().join("hardwared.yaml");
    let emulator_config = directory.path().join("emulator.yaml");
    let grpc = TcpListener::bind(("127.0.0.1", 0))?.local_addr()?;
    config::write_hardwared_with_grpc(
        &deployment,
        &format!("{{ type: sim, {ports} }}"),
        &format!("  listen: [{{ type: tcp, address: {grpc} }}]\n  maximum_lease_ms: 30000"),
        250.0,
    )?;
    fs::write(
        &emulator_config,
        config::emulator(&format!("{{ {emulator_ports} }}")),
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

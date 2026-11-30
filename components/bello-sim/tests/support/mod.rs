use std::io;

use bello_sim_can::{SimBus, SimSocket};

pub fn open_bus(daemon_port: u16, simulator_port: u16) -> io::Result<(SimBus, SimSocket)> {
    let bus = SimBus {
        daemon_port,
        simulator_port,
    };
    Ok((bus, bus.open_daemon()?))
}

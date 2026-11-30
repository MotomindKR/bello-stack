use bello_sim_can::SimBus;

pub fn bus(daemon_port: u16, simulator_port: u16) -> SimBus {
    SimBus {
        daemon_port,
        simulator_port,
    }
}

pub fn ports(bus: SimBus) -> String {
    format!(
        "daemon_port: {}, simulator_port: {}",
        bus.daemon_port, bus.simulator_port
    )
}

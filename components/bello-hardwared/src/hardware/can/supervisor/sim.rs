use std::io;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use bello_sim_can::{SimSocket, WireFrame};

use super::super::BusAccess;
use super::blocking::BlockingSocket;
use super::{BusSpec, CanFrame, FrameWriter, StandardFrame, WriteFailure};
use crate::config::BusTransportConfig;

impl FrameWriter for SimSocket {
    fn write_frame(&self, frame: CanFrame) -> Result<(), WriteFailure> {
        self.send(frame.into()).map_err(write_error)
    }

    fn write_standard(&self, frame: StandardFrame) -> Result<(), WriteFailure> {
        self.send_standard(frame).map_err(write_error)
    }

    fn fence_writes(&self) -> Result<(), String> {
        Ok(())
    }
}

fn write_error(error: io::Error) -> WriteFailure {
    WriteFailure {
        queue_full: matches!(
            error.kind(),
            io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
        ),
        detail: format!("sim CAN write failed: {error}"),
    }
}

impl BlockingSocket for SimSocket {
    type Writer = Self;

    fn open_pair(spec: &BusSpec) -> Result<(Self, Self)> {
        let BusTransportConfig::Sim(bus) = &spec.transport else {
            unreachable!("sim CAN supervisor requires a sim transport")
        };
        let socket = bus
            .open_daemon()
            .with_context(|| format!("opening {} ({})", spec.name, spec.transport.label()))?;
        socket.set_read_timeout(Some(Duration::from_millis(100)))?;
        Ok((socket.try_clone()?, socket))
    }

    fn receive(&self, access: &BusAccess) -> io::Result<Option<(WireFrame, Instant)>> {
        match self.recv_wire_timestamped() {
            Err(error) if error.kind() == io::ErrorKind::InvalidData => {
                access.reject_during_maintenance(Instant::now(), None);
                Ok(None)
            }
            result => result.map(Some),
        }
    }
}

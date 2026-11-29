#[cfg(target_os = "linux")]
use anyhow::Context;
use anyhow::Result;
#[cfg(target_os = "linux")]
use bello_sim_can::StandardFrame;
use bello_sim_can::{SimSocket, WireFrame};
use robstride_emulator::config::CanInterface;
#[cfg(target_os = "linux")]
use robstride_protocol::Frame;

pub(crate) enum CanEndpoint {
    Sim(SimSocket),
    #[cfg(target_os = "linux")]
    Socketcan(socketcan::CanSocket),
}

impl CanEndpoint {
    pub fn open(interface: &CanInterface) -> Result<Self> {
        Ok(match interface {
            CanInterface::Sim(bus) => {
                let socket = bus.open_simulator()?;
                socket.set_nonblocking(true)?;
                Self::Sim(socket)
            }
            #[cfg(target_os = "linux")]
            CanInterface::Socketcan(name) => {
                use socketcan::Socket;
                anyhow::ensure!(
                    !name.contains('/') && !name.contains(".."),
                    "invalid CAN interface name"
                );
                anyhow::ensure!(
                    std::path::Path::new("/sys/devices/virtual/net")
                        .join(name)
                        .is_dir(),
                    "native emulator validation requires a virtual CAN interface"
                );
                let socket = socketcan::CanSocket::open(name)?;
                socket.set_nonblocking(true)?;
                Self::Socketcan(socket)
            }
            #[cfg(not(target_os = "linux"))]
            CanInterface::Socketcan(_) => anyhow::bail!("SocketCAN requires Linux"),
        })
    }

    pub fn read(&self) -> Result<Option<WireFrame>> {
        let result = match self {
            Self::Sim(socket) => socket.recv_wire_timestamped().map(|(frame, _)| frame),
            #[cfg(target_os = "linux")]
            Self::Socketcan(socket) => {
                use socketcan::{EmbeddedFrame, Frame as _, Socket};
                match socket.read_frame() {
                    Ok(frame) => {
                        anyhow::ensure!(
                            !frame.is_error_frame() && !frame.is_remote_frame(),
                            "invalid CAN frame type"
                        );
                        if frame.is_extended() {
                            Ok(WireFrame::Extended(Frame {
                                id: frame.raw_id(),
                                data: frame.data().try_into()?,
                            }))
                        } else {
                            Ok(WireFrame::Standard(
                                StandardFrame::new(frame.raw_id().try_into()?, frame.data())
                                    .context("invalid standard CAN frame")?,
                            ))
                        }
                    }
                    Err(e) => Err(e),
                }
            }
        };
        match result {
            Ok(frame) => Ok(Some(frame)),
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::InvalidData
                ) =>
            {
                Ok(None)
            }
            Err(e) => Err(e.into()),
        }
    }

    pub fn write(&self, frame: WireFrame) -> Result<()> {
        match self {
            Self::Sim(socket) => match frame {
                WireFrame::Extended(frame) => Ok(socket.send(frame)?),
                WireFrame::Standard(frame) => Ok(socket.send_standard(frame)?),
            },
            #[cfg(target_os = "linux")]
            Self::Socketcan(socket) => {
                use socketcan::{CanFrame, EmbeddedFrame, ExtendedId, Socket, StandardId};
                let frame = match frame {
                    WireFrame::Extended(frame) => {
                        let id = ExtendedId::new(frame.id).context("invalid extended CAN id")?;
                        CanFrame::new(id, &frame.data)
                    }
                    WireFrame::Standard(frame) => {
                        let id = StandardId::new(frame.id()).context("invalid standard CAN id")?;
                        CanFrame::new(id, frame.data())
                    }
                }
                .context("invalid CAN payload")?;
                Ok(socket.write_frame(&frame)?)
            }
        }
    }
}

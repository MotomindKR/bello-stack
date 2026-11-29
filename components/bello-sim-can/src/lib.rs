use std::io::{self, ErrorKind};
use std::net::{Ipv4Addr, SocketAddrV4, UdpSocket};
use std::time::{Duration, Instant};

use robstride_protocol::Frame;
use serde::Deserialize;

mod clock;

const MAX_EXTENDED_ID: u32 = 0x1fff_ffff;
const FRAME_BYTES: usize = 12;
const PACKET_BYTES: usize = FRAME_BYTES + size_of::<u64>();

const STANDARD_FLAG: u32 = 1 << 31;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StandardFrame {
    id: u16,
    len: u8,
    payload: [u8; 8],
}

impl StandardFrame {
    pub fn new(id: u16, data: &[u8]) -> Option<Self> {
        if id > 0x7ff || data.len() > 8 {
            return None;
        }
        let mut payload = [0; 8];
        payload[..data.len()].copy_from_slice(data);
        Some(Self {
            id,
            len: data.len() as u8,
            payload,
        })
    }

    pub fn id(self) -> u16 {
        self.id
    }
    pub fn data(&self) -> &[u8] {
        &self.payload[..usize::from(self.len)]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WireFrame {
    Extended(Frame),
    Standard(StandardFrame),
}

#[derive(Clone, Copy, Debug, Deserialize, Eq, Hash, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct SimBus {
    pub daemon_port: u16,
    pub simulator_port: u16,
}

impl SimBus {
    pub fn validate(&self) -> io::Result<()> {
        if self.daemon_port == 0
            || self.simulator_port == 0
            || self.daemon_port == self.simulator_port
        {
            return Err(io::Error::new(
                ErrorKind::InvalidInput,
                "sim CAN requires two distinct nonzero UDP ports",
            ));
        }
        Ok(())
    }

    pub fn open_daemon(&self) -> io::Result<SimSocket> {
        self.open(self.daemon_port, self.simulator_port)
    }

    pub fn open_simulator(&self) -> io::Result<SimSocket> {
        self.open(self.simulator_port, self.daemon_port)
    }

    fn open(&self, local: u16, peer: u16) -> io::Result<SimSocket> {
        self.validate()?;
        let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, local))?;
        socket.set_write_timeout(Some(Duration::from_millis(2)))?;
        Ok(SimSocket {
            socket,
            peer: SocketAddrV4::new(Ipv4Addr::LOCALHOST, peer),
        })
    }
}

pub struct SimSocket {
    socket: UdpSocket,
    peer: SocketAddrV4,
}

impl SimSocket {
    pub fn try_clone(&self) -> io::Result<Self> {
        Ok(Self {
            socket: self.socket.try_clone()?,
            peer: self.peer,
        })
    }

    pub fn set_read_timeout(&self, timeout: Option<Duration>) -> io::Result<()> {
        self.socket.set_read_timeout(timeout)
    }

    pub fn set_nonblocking(&self, nonblocking: bool) -> io::Result<()> {
        self.socket.set_nonblocking(nonblocking)
    }

    pub fn send(&self, frame: Frame) -> io::Result<()> {
        if frame.id > MAX_EXTENDED_ID {
            return Err(io::Error::new(
                ErrorKind::InvalidInput,
                "invalid extended CAN id",
            ));
        }
        self.send_packet(frame.id, &frame.data)
    }

    pub fn send_standard(&self, frame: StandardFrame) -> io::Result<()> {
        self.send_packet(
            STANDARD_FLAG | (u32::from(frame.len) << 16) | u32::from(frame.id),
            frame.data(),
        )
    }

    fn send_packet(&self, header: u32, data: &[u8]) -> io::Result<()> {
        let mut packet = [0; PACKET_BYTES];
        packet[..4].copy_from_slice(&header.to_be_bytes());
        packet[4..4 + data.len()].copy_from_slice(data);
        packet[FRAME_BYTES..].copy_from_slice(&clock::monotonic_ns()?.to_be_bytes());
        self.socket.send_to(&packet, self.peer)?;
        Ok(())
    }

    pub fn recv(&self) -> io::Result<Frame> {
        match self.recv_packet().map_err(skip_invalid)?.0 {
            WireFrame::Extended(frame) => Ok(frame),
            WireFrame::Standard(_) => Err(ErrorKind::WouldBlock.into()),
        }
    }

    /// Receive a frame and its loopback peer's send time on the local monotonic timeline.
    pub fn recv_timestamped(&self) -> io::Result<(Frame, Instant)> {
        match self.recv_wire_timestamped().map_err(skip_invalid)? {
            (WireFrame::Extended(frame), received) => Ok((frame, received)),
            (WireFrame::Standard(_), _) => Err(ErrorKind::WouldBlock.into()),
        }
    }

    pub fn recv_wire_timestamped(&self) -> io::Result<(WireFrame, Instant)> {
        let (frame, sent_ns) = self.recv_packet()?;
        // Sample Instant first so a pause between clock reads can only increase the age.
        let now = Instant::now();
        let age_ns = clock::monotonic_ns()?
            .checked_sub(sent_ns)
            .ok_or(ErrorKind::WouldBlock)?;
        let sent = now
            .checked_sub(Duration::from_nanos(age_ns))
            .ok_or(ErrorKind::WouldBlock)?;
        Ok((frame, sent))
    }

    fn recv_packet(&self) -> io::Result<(WireFrame, u64)> {
        // One extra byte distinguishes an oversized datagram from a valid packet.
        let mut packet = [0; PACKET_BYTES + 1];
        let (size, source) = match self.socket.recv_from(&mut packet) {
            Ok(received) => received,
            // Winsock reports oversized UDP datagrams as WSAEMSGSIZE instead of truncating.
            #[cfg(windows)]
            Err(error) if error.raw_os_error() == Some(10040) => {
                return Err(ErrorKind::WouldBlock.into());
            }
            // Windows reports ICMP port unreachable from a prior send here.
            Err(error) if error.kind() == ErrorKind::ConnectionReset => {
                return Err(ErrorKind::WouldBlock.into());
            }
            Err(error) => return Err(error),
        };
        let id = u32::from_be_bytes(packet[..4].try_into().unwrap());
        if source != self.peer.into() {
            return Err(ErrorKind::WouldBlock.into());
        }
        if size != PACKET_BYTES {
            return Err(ErrorKind::InvalidData.into());
        }
        let frame = if id <= MAX_EXTENDED_ID {
            WireFrame::Extended(Frame {
                id,
                data: packet[4..FRAME_BYTES].try_into().unwrap(),
            })
        } else {
            if id & !(STANDARD_FLAG | 0xf0000 | 0x7ff) != 0 || id & STANDARD_FLAG == 0 {
                return Err(ErrorKind::InvalidData.into());
            }
            let len = ((id >> 16) & 0xf) as usize;
            let data = packet[4..FRAME_BYTES]
                .get(..len)
                .ok_or(ErrorKind::InvalidData)?;
            WireFrame::Standard(StandardFrame::new((id & 0x7ff) as u16, data).unwrap())
        };
        Ok((
            frame,
            u64::from_be_bytes(packet[FRAME_BYTES..PACKET_BYTES].try_into().unwrap()),
        ))
    }
}

fn skip_invalid(error: io::Error) -> io::Error {
    if error.kind() == ErrorKind::InvalidData {
        ErrorKind::WouldBlock.into()
    } else {
        error
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_complete_extended_frames_from_the_configured_peer_are_delivered() {
        let bind = || UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let receiver = bind();
        let address = receiver.local_addr().unwrap();
        let peer = bind();
        let endpoint = SimSocket {
            socket: receiver,
            peer: SocketAddrV4::new(Ipv4Addr::LOCALHOST, peer.local_addr().unwrap().port()),
        };
        endpoint
            .set_read_timeout(Some(Duration::from_secs(1)))
            .unwrap();

        bind().send_to(&[0; PACKET_BYTES], address).unwrap();
        assert_eq!(endpoint.recv().unwrap_err().kind(), ErrorKind::WouldBlock);
        for invalid in [
            &[0; FRAME_BYTES][..],
            &[0; PACKET_BYTES + 4][..],
            &[0xff; PACKET_BYTES][..],
        ] {
            peer.send_to(invalid, address).unwrap();
            assert_eq!(endpoint.recv().unwrap_err().kind(), ErrorKind::WouldBlock);
        }
        let mut valid = [0; PACKET_BYTES];
        valid[..FRAME_BYTES].copy_from_slice(&[0x1f, 0xff, 0xff, 0xff, 0, 1, 2, 3, 4, 5, 6, 7]);
        valid[FRAME_BYTES..].copy_from_slice(&clock::monotonic_ns().unwrap().to_be_bytes());
        peer.send_to(&valid, address).unwrap();
        let received = endpoint.recv().unwrap();
        assert_eq!(received.id, MAX_EXTENDED_ID);
        assert_eq!(received.data, [0, 1, 2, 3, 4, 5, 6, 7]);
        endpoint.send(received).unwrap();
        peer.set_read_timeout(Some(Duration::from_secs(1))).unwrap();
        let mut packet = [0; PACKET_BYTES];
        assert_eq!(
            peer.recv_from(&mut packet).unwrap(),
            (PACKET_BYTES, address)
        );
        assert_eq!(packet[..FRAME_BYTES], valid[..FRAME_BYTES]);
    }

    #[test]
    fn timestamped_receive_includes_time_spent_in_the_queue() {
        let receiver = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let sender = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let endpoint = SimSocket {
            peer: SocketAddrV4::new(Ipv4Addr::LOCALHOST, sender.local_addr().unwrap().port()),
            socket: receiver,
        };
        let sender = SimSocket {
            peer: SocketAddrV4::new(
                Ipv4Addr::LOCALHOST,
                endpoint.socket.local_addr().unwrap().port(),
            ),
            socket: sender,
        };
        endpoint
            .set_read_timeout(Some(Duration::from_secs(1)))
            .unwrap();
        let mut future = [0; PACKET_BYTES];
        future[FRAME_BYTES..].copy_from_slice(&u64::MAX.to_be_bytes());
        sender.socket.send_to(&future, sender.peer).unwrap();
        assert_eq!(
            endpoint.recv_timestamped().unwrap_err().kind(),
            ErrorKind::WouldBlock
        );

        for data in [&[][..], &[0x35], &[0x01, 1, 2, 3, 4, 5, 6], &[0xff; 8]] {
            let frame = StandardFrame::new(0x7ff, data).unwrap();
            sender.send_standard(frame).unwrap();
            assert_eq!(
                endpoint.recv_wire_timestamped().unwrap().0,
                WireFrame::Standard(frame)
            );
        }

        let frame = Frame {
            id: 1,
            data: [7; 8],
        };
        sender.send(frame).unwrap();
        let sent_by = Instant::now();
        drop(sender);
        std::thread::sleep(Duration::from_millis(20));
        let (received, timestamp) = endpoint.recv_timestamped().unwrap();
        assert_eq!(received, frame);
        assert!(timestamp <= sent_by);
    }
}

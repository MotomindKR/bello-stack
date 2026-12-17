use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, TryRecvError, bounded};
use gsusbio::{Bitrate, CanFrame as UsbFrame, CanId, CanSender, CanSocket, ReceiveEvent};
use tokio::runtime::{Builder, Handle};
use tracing::warn;

use super::{
    BusSpec, BusTxQueues, CanFrame, FrameSinks, FrameWriter, StandardFrame, WriteFailure,
    prepare_reconnect, reject_queued, run_tx,
};
use crate::config::BusTransportConfig;
use crate::hardware::lifecycle::{Backoff, DeviceLifecycle};
use bello_sim_can::WireFrame;

const TRANSFER_TIMEOUT: Duration = Duration::from_millis(50);

pub(super) fn run(
    spec: BusSpec,
    queues: BusTxQueues,
    frames: FrameSinks,
    lifecycle: DeviceLifecycle,
    shutdown: Arc<AtomicBool>,
) {
    let runtime = match Builder::new_current_thread().enable_all().build() {
        Ok(runtime) => runtime,
        Err(error) => {
            lifecycle.enter_fault(format!("creating GS-USB runtime: {error}"));
            reject_queued(&queues, "GS-USB runtime could not start");
            return;
        }
    };
    let mut backoff = Backoff::new(spec.reconnect);
    lifecycle.mark_connecting(format!("opening {}", spec.transport.label()));
    while !shutdown.load(Ordering::Acquire) {
        let result = runtime.block_on(async {
            let socket = connect(&spec).await?;
            backoff.opened();
            run_session(socket, &spec, &queues, &frames, &shutdown, &lifecycle).await
        });
        if shutdown.load(Ordering::Acquire) {
            break;
        }
        if let Err(detail) = result {
            prepare_reconnect(&spec, &lifecycle, &queues, detail, &shutdown, &mut backoff);
        }
    }
    reject_queued(&queues, "GS-USB supervisor stopped");
    lifecycle.shutdown("GS-USB supervisor stopped");
}

async fn connect(spec: &BusSpec) -> Result<CanSocket, String> {
    let BusTransportConfig::Gsusb { serial, channel } = &spec.transport else {
        unreachable!("GS-USB supervisor requires a GS-USB transport")
    };
    let mut selected = None;
    for device in CanSocket::scan().await.map_err(|error| error.to_string())? {
        let found = match device.serial_number().await {
            Ok(found) => found,
            Err(error) => {
                warn!(%error, "could not read GS-USB device serial number");
                continue;
            }
        };
        if found.as_deref() == Some(serial.as_str()) && selected.replace(device).is_some() {
            return Err(format!("more than one GS-USB device has serial {serial}"));
        }
    }
    let device = selected.ok_or_else(|| format!("GS-USB device {serial} was not found"))?;
    CanSocket::builder(device)
        .channel(*channel)
        .nominal_bitrate(Bitrate::Custom(spec.bitrate))
        .command_timeout(TRANSFER_TIMEOUT)
        .connect()
        .await
        .map_err(|error| format!("connecting GS-USB device {serial}: {error}"))
}

struct UsbWriter {
    sender: CanSender,
    runtime: Handle,
}

impl UsbWriter {
    fn write(&self, wire: UsbFrame) -> Result<(), WriteFailure> {
        self.runtime
            .block_on(self.sender.send(wire))
            .map_err(|error| WriteFailure::fatal(format!("GS-USB write failed: {error}")))
    }
}

impl FrameWriter for UsbWriter {
    fn write_frame(&self, frame: CanFrame) -> Result<(), WriteFailure> {
        self.write(encode_frame(frame).map_err(WriteFailure::fatal)?)
    }

    fn write_standard(&self, frame: StandardFrame) -> Result<(), WriteFailure> {
        let id =
            CanId::standard(frame.id()).map_err(|error| WriteFailure::fatal(error.to_string()))?;
        self.write(
            UsbFrame::classic(id, frame.data())
                .map_err(|error| WriteFailure::fatal(error.to_string()))?,
        )
    }

    fn fence_writes(&self) -> Result<(), String> {
        let deadline = Instant::now() + TRANSFER_TIMEOUT;
        loop {
            let stats = self.sender.stats();
            if stats.usb_errors != 0 {
                return Err("GS-USB failed before the maintenance transmit fence".into());
            }
            if stats.tx_writes == stats.tx_echoes {
                return Ok(());
            }
            if Instant::now() >= deadline {
                return Err("GS-USB transmit confirmations timed out before maintenance".into());
            }
            thread::sleep(Duration::from_micros(200));
        }
    }
}

fn encode_frame(frame: CanFrame) -> Result<UsbFrame, String> {
    let id = CanId::extended(frame.id).map_err(|error| error.to_string())?;
    UsbFrame::classic(id, &frame.data).map_err(|error| error.to_string())
}

fn decode_frame(frame: UsbFrame) -> Option<WireFrame> {
    if frame.is_remote() || frame.is_fd() {
        return None;
    }
    let id = frame.id().value();
    if frame.id().is_extended() {
        Some(WireFrame::Extended(robstride_protocol::Frame {
            id,
            data: frame.data().try_into().ok()?,
        }))
    } else {
        StandardFrame::new(id.try_into().ok()?, frame.data()).map(WireFrame::Standard)
    }
}

fn check_tx_failure(failures: &Receiver<String>) -> Result<(), String> {
    match failures.try_recv() {
        Ok(detail) => Err(detail),
        Err(TryRecvError::Disconnected) => Err("GS-USB transmit worker exited".into()),
        Err(TryRecvError::Empty) => Ok(()),
    }
}

async fn run_session(
    socket: CanSocket,
    spec: &BusSpec,
    queues: &BusTxQueues,
    frames: &FrameSinks,
    shutdown: &Arc<AtomicBool>,
    lifecycle: &DeviceLifecycle,
) -> Result<(), String> {
    let (sender, mut receiver) = socket.split();
    let session_stop = Arc::new(AtomicBool::new(false));
    let (failure_tx, failure_rx) = bounded(2);
    let writer = UsbWriter {
        sender: sender.clone(),
        runtime: Handle::current(),
    };
    let tx_spec = spec.clone();
    let tx_queues = queues.clone();
    let tx_shutdown = shutdown.clone();
    let tx_stop = session_stop.clone();
    let tx = thread::Builder::new()
        .name(format!("{}-usb-tx", spec.name))
        .spawn(move || {
            run_tx(
                writer,
                &tx_spec,
                &tx_queues,
                &tx_shutdown,
                &tx_stop,
                &failure_tx,
            )
        })
        .map_err(|error| error.to_string())?;
    let counters = sender.clone();
    queues
        .access
        .connected(Some(Box::new(move || counters.stats().rx_frames)));
    lifecycle.mark_online(format!("{} online", spec.transport.label()));
    let mut ticker = tokio::time::interval(Duration::from_millis(20));
    let mut sequence = 0;
    let result = loop {
        tokio::select! {
            _ = ticker.tick() => {
                if shutdown.load(Ordering::Acquire) {
                    break Ok(());
                }
                let stats = receiver.stats();
                if stats.usb_errors > 0 {
                    break Err("GS-USB transfer failed".into());
                }
                if stats.rx_dropped > 0 || stats.malformed_frames > 0 {
                    break Err(format!(
                        "GS-USB receive loss (dropped: {}, malformed: {})",
                        stats.rx_dropped, stats.malformed_frames
                    ));
                }
                if let Err(detail) = check_tx_failure(&failure_rx) {
                    break Err(detail);
                }
            }
            event = receiver.recv_event() => {
                let stats = receiver.stats();
                if stats.rx_dropped != 0 || stats.malformed_frames != 0 || stats.usb_errors != 0 {
                    break Err("GS-USB receive unavailable or frames lost".into());
                }
                match event {
                    Ok(Some(ReceiveEvent::Frame(received))) => {
                        sequence += 1;
                        let Some(frame) = decode_frame(received.frame) else {
                            queues.access.reject_during_maintenance(Instant::now(), Some(sequence));
                            continue;
                        };
                        if let Err(detail) = frames.route(&queues.access, &spec.name, frame, Instant::now(), Some(sequence)) {
                            break Err(detail);
                        }
                    }
                    Ok(Some(ReceiveEvent::ErrorFrame { can_id, .. })) => {
                        break Err(format!("GS-USB CAN error frame {can_id:#x}"));
                    }
                    Ok(Some(ReceiveEvent::Overflow { .. })) => {
                        break Err("GS-USB receive overflow".into());
                    }
                    Ok(None) => break Err("GS-USB receiver closed".into()),
                    Err(error) => break Err(format!("GS-USB receive failed: {error}")),
                }
            }
        }
    };
    queues.access.disconnected(
        result
            .as_ref()
            .err()
            .map_or("GS-USB session stopped", String::as_str),
    );
    session_stop.store(true, Ordering::Release);
    let joined = tokio::task::spawn_blocking(move || tx.join()).await;
    let _ = tokio::time::timeout(Duration::from_secs(1), sender.close()).await;
    if !matches!(joined, Ok(Ok(()))) {
        return Err("GS-USB transmit worker panicked".into());
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classic_extended_frames_round_trip_through_usb_boundary() {
        let original = CanFrame {
            id: 0x1234567,
            data: [1, 2, 3, 4, 5, 6, 7, 8],
        };
        let wire = encode_frame(original).unwrap();
        assert_eq!(
            decode_frame(wire),
            Some(WireFrame::Extended(original.into()))
        );
    }

    #[test]
    fn distinguishes_standard_frames_from_extended_robstride_frames() {
        let standard = UsbFrame::classic(CanId::standard(1).unwrap(), &[0; 8]).unwrap();
        let short = UsbFrame::classic(CanId::extended(1).unwrap(), &[0; 7]).unwrap();
        assert_eq!(
            decode_frame(standard),
            StandardFrame::new(1, &[0; 8]).map(WireFrame::Standard)
        );
        assert!(decode_frame(short).is_none());
        assert!(
            encode_frame(CanFrame {
                id: 1 << 29,
                data: [0; 8]
            })
            .is_err()
        );
    }

    #[test]
    fn disconnected_transmit_worker_ends_usb_session() {
        let (failure_tx, failure_rx) = bounded(1);
        assert!(check_tx_failure(&failure_rx).is_ok());
        drop(failure_tx);
        assert_eq!(
            check_tx_failure(&failure_rx),
            Err("GS-USB transmit worker exited".into())
        );
    }
}

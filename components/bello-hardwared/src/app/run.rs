use std::future::Future;
use std::path::Path;
use std::pin::Pin;
use std::sync::Arc;
use std::time::Duration;

use anyhow::{Result, anyhow};
use tokio::sync::watch;

use super::HardwareDaemon;
use super::listener::GrpcIncoming;
use crate::api::grpc::GrpcListenSpec;
use crate::api::grpc::HardwareGrpc;
use crate::config::ResolvedTopology;
use crate::telemetry::Telemetry;
use bello_hardware_api::hand_service_server::HandServiceServer;
use bello_hardware_api::hardware_service_server::HardwareServiceServer;
use bello_hardware_api::motor_configuration_service_server::MotorConfigurationServiceServer;

pub fn check(config_path: impl AsRef<Path>) -> Result<()> {
    let config_path = config_path.as_ref();
    ResolvedTopology::load(config_path)?.validate_platform()?;
    println!("{}: configuration is valid", config_path.display());
    Ok(())
}

pub async fn run(config_path: impl AsRef<Path>) -> Result<()> {
    let mut topology = ResolvedTopology::load(config_path)?;
    topology.validate_platform()?;
    let directory = super::transport_ownership::state_directory()?;
    let listen = topology.grpc().listen().to_vec();
    let mut listeners = Vec::with_capacity(listen.len());
    for spec in &listen {
        match spec {
            GrpcListenSpec::Tcp(address)
                if !address.ip().is_loopback() && !topology.grpc().uses_tls() =>
            {
                tracing::warn!(%address, "gRPC control is exposed without transport encryption or authentication");
            }
            GrpcListenSpec::Tcp(address)
                if !address.ip().is_loopback()
                    && !topology.grpc().requires_client_certificate() =>
            {
                tracing::warn!(%address, "gRPC TLS is enabled without client authentication");
            }
            _ => {}
        }
        let maintenance = !matches!(spec, GrpcListenSpec::Tcp(address) if !address.ip().is_loopback() && !topology.grpc().requires_client_certificate());
        listeners.push((
            GrpcIncoming::bind(spec)?,
            topology.grpc().server(spec)?,
            maintenance,
        ));
    }
    let mut signals = ShutdownSignals::install()?;
    let telemetry = Telemetry::new(topology.telemetry_capacity());
    let (server_shutdown_tx, server_shutdown_rx) = watch::channel(false);
    let (watchdog_shutdown_tx, watchdog_shutdown_rx) = watch::channel(false);
    let source = topology.cameras.take();
    let daemon = HardwareDaemon::start(topology, telemetry, directory)?;
    let (cameras, mut capture_tasks) =
        super::cameras::Cameras::start(source, server_shutdown_rx.clone());
    let watchdog = tokio::spawn(HardwareDaemon::lease_watchdog(
        Arc::downgrade(&daemon),
        watchdog_shutdown_rx,
    ));

    tracing::info!(?listen, "Bello hardware daemon ready");
    type ServerFuture =
        Pin<Box<dyn Future<Output = Result<(), tonic::transport::Error>> + Send + 'static>>;
    let mut servers = tokio::task::JoinSet::new();
    for (incoming, mut server, maintenance) in listeners {
        let shutdown = server_shutdown_rx.clone();
        let grpc = HardwareGrpc::new(daemon.clone(), shutdown.clone());
        let maintenance = maintenance.then(|| MotorConfigurationServiceServer::new(grpc.clone()));
        let cameras = bello_hardware_api::camera::camera_source_service_server::CameraSourceServiceServer::new(cameras.clone());
        let hands = HandServiceServer::new(grpc.clone());
        let service = HardwareServiceServer::new(grpc);
        let future: ServerFuture = match incoming {
            GrpcIncoming::Tcp(incoming) => Box::pin(
                server
                    .add_service(service)
                    .add_service(cameras)
                    .add_service(hands)
                    .add_optional_service(maintenance)
                    .serve_with_incoming_shutdown(incoming, wait_for_shutdown(shutdown)),
            ),
            #[cfg(unix)]
            GrpcIncoming::Unix { incoming, socket } => Box::pin(async move {
                let _socket = socket;
                server
                    .add_service(service)
                    .add_service(cameras)
                    .add_service(hands)
                    .add_optional_service(maintenance)
                    .serve_with_incoming_shutdown(incoming, wait_for_shutdown(shutdown))
                    .await
            }),
        };
        servers.spawn(future);
    }
    let server_result = tokio::select! {
        result = servers.join_next() => match result {
            Some(Ok(Err(error))) => Err(anyhow::Error::from(error)),
            Some(Err(error)) => Err(anyhow::Error::from(error)),
            _ => Err(anyhow!("gRPC listener stopped unexpectedly")),
        },
        signal = signals.wait() => signal,
    };
    begin_shutdown(&daemon, &watchdog_shutdown_tx, &server_shutdown_tx);
    let drained = tokio::time::timeout(Duration::from_secs(2), async {
        while let Some(result) = servers.join_next().await {
            result
                .map_err(anyhow::Error::from)?
                .map_err(anyhow::Error::from)?;
        }
        Ok::<(), anyhow::Error>(())
    })
    .await;
    let drain_result = match drained {
        Ok(result) => result,
        Err(_) => {
            tracing::warn!("gRPC drain deadline expired; forcing server shutdown");
            Ok(())
        }
    };
    servers.abort_all();
    while servers.join_next().await.is_some() {}

    while let Some(result) = capture_tasks.join_next().await {
        if let Err(error) = result {
            tracing::warn!(%error, "camera task stopped unexpectedly");
        }
    }
    let _ = watchdog.await;
    drop(daemon);
    server_result.and(drain_result)
}

/// Stops lease expiry, publishes and joins final group state, then lets gRPC
/// streams drain that queued telemetry. Each operation is idempotent.
fn begin_shutdown(
    daemon: &HardwareDaemon,
    watchdog_shutdown: &watch::Sender<bool>,
    server_shutdown: &watch::Sender<bool>,
) {
    let _ = watchdog_shutdown.send(true);
    daemon.shutdown();
    let _ = server_shutdown.send(true);
}

#[cfg(unix)]
struct ShutdownSignals {
    interrupt: tokio::signal::unix::Signal,
    terminate: tokio::signal::unix::Signal,
}

#[cfg(unix)]
impl ShutdownSignals {
    fn install() -> Result<Self> {
        Ok(Self {
            interrupt: tokio::signal::unix::signal(tokio::signal::unix::SignalKind::interrupt())?,
            terminate: tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())?,
        })
    }

    async fn wait(&mut self) -> Result<()> {
        tokio::select! {
            received = self.interrupt.recv() => received
                .ok_or_else(|| anyhow!("SIGINT handler closed unexpectedly"))
                .map(|_| ()),
            received = self.terminate.recv() => received
            .ok_or_else(|| anyhow!("SIGTERM handler closed unexpectedly"))
            .map(|_| ()),
        }
    }
}

#[cfg(not(unix))]
struct ShutdownSignals;

#[cfg(not(unix))]
impl ShutdownSignals {
    fn install() -> Result<Self> {
        Ok(Self)
    }

    async fn wait(&mut self) -> Result<()> {
        tokio::signal::ctrl_c().await.map_err(anyhow::Error::from)
    }
}

async fn wait_for_shutdown(mut shutdown: watch::Receiver<bool>) {
    while !*shutdown.borrow() {
        if shutdown.changed().await.is_err() {
            break;
        }
    }
}

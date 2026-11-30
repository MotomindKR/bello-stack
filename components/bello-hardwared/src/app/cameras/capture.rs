use super::{Cameras, frames::Frames, media::Publisher};
use anyhow::{Context, Result, ensure};
use bello_hardware_api as proto;
use bello_hardware_api::camera::{
    config::{Binding, Source, Transport},
    sim_pipe::Input,
};
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
    sync::Arc,
    time::Duration,
};
use tokio::sync::watch;

#[cfg(target_os = "linux")]
mod usb;

pub(super) fn start(
    source: Source,
    shutdown: watch::Receiver<bool>,
) -> (Cameras, tokio::task::JoinSet<()>) {
    let mut sessions = Vec::new();
    let mut sockets: BTreeMap<PathBuf, Vec<Binding>> = BTreeMap::new();
    for binding in source.0 {
        match &binding.transport {
            Transport::Mujoco { socket } => {
                sockets.entry(socket.clone()).or_default().push(binding)
            }
            Transport::V4l2 { .. } => sessions.push(vec![binding]),
        }
    }
    sessions.extend(sockets.into_values());
    let mut cameras = Cameras::default();
    let mut tasks = tokio::task::JoinSet::new();
    for bindings in sessions {
        for binding in &bindings {
            cameras
                .by_name
                .insert(binding.camera.name.clone(), cameras.sources.len());
        }
        let (live, receiver) = watch::channel(None);
        cameras.sources.push(receiver);
        tasks.spawn(supervise(bindings.into(), live, shutdown.clone()));
    }
    (cameras, tasks)
}

fn stopped(shutdown: &watch::Receiver<bool>) -> bool {
    *shutdown.borrow() || shutdown.has_changed().is_err()
}

async fn supervise(
    bindings: Arc<[Binding]>,
    live: watch::Sender<Option<Frames>>,
    mut shutdown: watch::Receiver<bool>,
) {
    while !stopped(&shutdown) {
        let group = bindings.clone();
        let state = live.clone();
        let stop = shutdown.clone();
        let result = tokio::task::spawn_blocking(move || session(&group, state, &stop)).await;
        live.send_replace(None);
        if stopped(&shutdown) {
            break;
        }
        let error = match result {
            Ok(Ok(())) => break,
            Ok(Err(error)) => error,
            Err(error) => error.into(),
        };
        tracing::warn!(camera = %bindings[0].camera.name, %error, "camera capture stopped; retrying");
        tokio::select! {
            _ = tokio::time::sleep(Duration::from_secs(1)) => {},
            _ = shutdown.changed() => break,
        }
    }
}

fn session(
    bindings: &[Binding],
    live: watch::Sender<Option<Frames>>,
    stop: &watch::Receiver<bool>,
) -> Result<()> {
    let output = Publisher::new(bindings.iter().map(Binding::stream_info).collect())?;
    let mut first = true;
    let publish = |frame| {
        output.publish(frame)?;
        if first {
            live.send_replace(Some(output.frames().clone()));
            first = false;
        }
        Ok(())
    };
    let result = match &bindings[0].transport {
        Transport::Mujoco { socket } => simulated(socket, bindings, stop, publish),
        #[cfg(target_os = "linux")]
        Transport::V4l2 { device } => usb::capture(&bindings[0].camera, device, stop, publish),
        #[cfg(not(target_os = "linux"))]
        Transport::V4l2 { .. } => Err(anyhow::anyhow!("V4L2 capture requires Linux")),
    };
    live.send_replace(None);
    result
}

fn simulated(
    socket: &Path,
    bindings: &[Binding],
    stop: &watch::Receiver<bool>,
    mut publish: impl FnMut(proto::CameraFrame) -> Result<()>,
) -> Result<()> {
    let input = Input::open(socket)?;
    let mut sample = input.sample()?;
    let catalog = Input::catalog(&sample)?;
    for binding in bindings {
        let name = &binding.camera.name;
        let stream = catalog
            .streams
            .iter()
            .find(|s| &s.camera.name == name)
            .with_context(|| format!("simulator is missing camera {name}"))?;
        let (info, layout) = binding.stream_info();
        ensure!(
            stream.camera == info && stream.layout() == layout,
            "simulator camera {name} disagrees with the hardware description"
        );
    }
    while !stopped(stop) {
        let frame = Input::frame(&sample)?;
        if bindings.iter().any(|b| b.camera.name == frame.name) {
            publish(frame)?;
        }
        sample = input.sample()?;
    }
    Ok(())
}

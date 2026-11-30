use crate::support::{
    power::{RunningGroup, iwc},
    scenario::{CommandStream, HardwareClient, inventory},
    sim,
};
use anyhow::{Context, Result};
use bello_hardware_api as api;
use bello_hardware_api::camera::{self, monotonic_ns, sim_pipe};
use bello_hardware_api::{AcquireLeaseResponse, RenewLeaseRequest};
use gst::prelude::*;
use std::path::{Path, PathBuf};
use std::{fs, io::Write, time::Duration};
use tokio::time::{sleep, timeout};

const DECLARATION: &str =
    "- {name: stereo, link: base, layout: stereo, calibration: stereo.yaml, fps: 30}";
const CALIBRATION: &str = "width: 1024
height: 1024
left: &eye {camera_to_link: [0,0,0,1,0,0,0], intrinsics: [8,8,8,8]}
right: *eye
";

fn configure(directory: &Path) -> Result<()> {
    fs::write(directory.join("stereo.yaml"), CALIBRATION)?;
    writeln!(
        fs::OpenOptions::new()
            .append(true)
            .open(directory.join("e2e-hardware.yaml"))?,
        "\ncameras:\n{DECLARATION}\n{}",
        DECLARATION.replace("name: stereo", "name: side")
    )?;
    Ok(())
}
fn fixture_camera(directory: &Path) -> Result<camera::config::Camera> {
    let mut cameras = camera::config::inventory(
        serde_yaml::from_str(DECLARATION)?,
        &directory.join("e2e-hardware.yaml"),
        |name| name == "stereo",
    )?;
    Ok(cameras.remove("stereo").unwrap())
}
struct Source(tokio::task::JoinHandle<()>);
impl Drop for Source {
    fn drop(&mut self) {
        self.0.abort();
    }
}
async fn source(
    socket: &Path,
    calibration: &camera::config::Camera,
    frame: api::CameraFrame,
) -> Result<Source> {
    let stream = sim_pipe::Stream {
        camera: calibration.info("mujoco"),
        layout: calibration.layout().into(),
    };
    let output = sim_pipe::Output::open(socket, vec![stream]).await?;
    Ok(Source(tokio::spawn(async move {
        loop {
            output.publish(frame.clone()).unwrap();
            sleep(Duration::from_millis(30)).await;
        }
    })))
}
async fn read_both(hardware: &mut HardwareClient, expected: &api::CameraFrame) -> Result<PathBuf> {
    let catalog = timeout(Duration::from_secs(15), async {
        loop {
            match hardware.get_cameras(api::GetCamerasRequest {}).await {
                Ok(result) if result.get_ref().local_sources.contains_key(&expected.name) => {
                    return anyhow::Ok(result.into_inner());
                }
                Ok(_) => sleep(Duration::from_millis(30)).await,
                Err(error) if error.code() == tonic::Code::Unavailable => {
                    sleep(Duration::from_millis(30)).await
                }
                Err(error) => return Err(error.into()),
            }
        }
    })
    .await
    .with_context(|| format!("camera {} did not appear in the catalog", expected.name))??;
    let metadata: serde_yaml::Value = serde_yaml::from_str(
        &catalog
            .cameras
            .iter()
            .find(|c| c.name == expected.name)
            .unwrap()
            .metadata_json,
    )?;
    assert_eq!(metadata["stereo"]["left"]["link"].as_str(), Some("base"));
    let local = &catalog.local_sources[&expected.name];
    assert_eq!(local.layout(), api::CameraLayout::StereoSideBySide);
    let mut frames = hardware
        .watch_frames(api::WatchFramesRequest {
            name: expected.name.clone(),
            latest_only: true,
        })
        .await?
        .into_inner();
    let frame = timeout(Duration::from_secs(3), frames.message())
        .await
        .with_context(|| format!("timed out waiting for a gRPC frame from {}", expected.name))??
        .context("gRPC camera closed")?
        .frame;
    assert!(
        frame.as_ref() == Some(expected),
        "gRPC frame differs from source"
    );
    let reader = gst::ElementFactory::make("unixfdsrc")
        .property("socket-path", &local.unixfd_socket)
        .build()?;
    let sink = gst_app::AppSink::builder().sync(false).build();
    let pipeline = gst::Pipeline::new();
    pipeline.add_many([&reader, sink.upcast_ref()])?;
    reader.link(&sink)?;
    pipeline.set_state(gst::State::Playing)?;
    let sample = sink.try_pull_sample(gst::ClockTime::from_seconds(3));
    pipeline.set_state(gst::State::Null)?;
    let sample = sample.context("missing local JPEG")?;
    assert!(
        sample.buffer().unwrap().map_readable()?.as_slice() == expected.jpeg,
        "local JPEG differs from source"
    );
    Ok(PathBuf::from(&local.unixfd_socket))
}

async fn restart_and_check(
    socket: &Path,
    directory: &Path,
    hardware: &mut HardwareClient,
    lease: &AcquireLeaseResponse,
) -> Result<()> {
    let calibration = fixture_camera(directory)?;
    let now = monotonic_ns();
    let mut frame = api::CameraFrame {
        name: "stereo".into(),
        sequence: 203,
        capture_ns: now - 100,
        received_ns: now - 5,
        simulation_time_ns: Some(800_000_000),
        jpeg: vec![0xff, 0xd8, 1, 2, 3, 0xff, 0xd9],
        flags: 0,
    };
    let first = source(socket, &calibration, frame.clone()).await?;
    let mut side_camera = calibration.clone();
    side_camera.name = "side".into();
    let mut side_frame = frame.clone();
    side_frame.name = side_camera.name.clone();
    let _side = source(
        &socket.with_file_name("side.sock"),
        &side_camera,
        side_frame.clone(),
    )
    .await?;
    let side_path = read_both(hardware, &side_frame).await?;
    let old = read_both(hardware, &frame).await?;
    let mut old_subscription = hardware
        .watch_frames(api::WatchFramesRequest {
            name: frame.name.clone(),
            latest_only: true,
        })
        .await?
        .into_inner();
    drop(first);
    timeout(Duration::from_secs(12), async {
        while old.exists() {
            sleep(Duration::from_millis(25)).await;
        }
    })
    .await
    .context("disconnected camera kept its local output")?;
    timeout(Duration::from_secs(3), async {
        while old_subscription.message().await?.is_some() {}
        anyhow::Ok(())
    })
    .await??;
    let offline = hardware
        .watch_frames(api::WatchFramesRequest {
            name: frame.name.clone(),
            latest_only: true,
        })
        .await
        .unwrap_err();
    assert_eq!(offline.code(), tonic::Code::Unavailable);
    assert_eq!(read_both(hardware, &side_frame).await?, side_path);
    hardware
        .renew_lease(RenewLeaseRequest {
            token: lease.token.clone(),
            requested_duration_ms: 30000,
        })
        .await?;
    // Exercise both transports beyond the default gRPC message limit on reconnect.
    frame.jpeg.truncate(frame.jpeg.len() - 2);
    frame.jpeg.resize(4 * 1024 * 1024 + 1, 0);
    frame.jpeg.extend_from_slice(&[0xff, 0xd9]);
    frame.sequence = 1;
    frame.simulation_time_ns = Some(42);
    let _second = source(socket, &calibration, frame.clone()).await?;
    let new = read_both(hardware, &frame).await?;
    assert_ne!(old, new);
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn camera_reconnect_preserves_motor_lease_and_overcurrent_response() -> Result<()> {
    let tmp = tempfile::tempdir_in("/tmp")?;
    let socket = tmp.path().join("sim.sock");
    let mut group = RunningGroup::start(22210, sim::bus(22211, 22212), 30000, |dir| {
        configure(dir)?;
        writeln!(fs::OpenOptions::new().append(true).open(dir.join("hardwared.yaml"))?,
            "cameras:\n  stereo: {{ type: mujoco, socket: {} }}\n  side: {{ type: mujoco, socket: {} }}",
            socket.display(), socket.with_file_name("side.sock").display())?;
        Ok(())
    }).await?;
    group.client = group
        .client
        .max_decoding_message_size(camera::MAX_FRAME_MESSAGE_BYTES);
    let _commands = CommandStream::start(&group.client, &group.lease).await?;
    {
        let healthy = iwc(0)?;
        let restart = restart_and_check(
            &socket,
            group.directory.path(),
            &mut group.client,
            &group.lease,
        );
        tokio::pin!(restart);
        let mut heartbeat = tokio::time::interval(Duration::from_millis(10));
        loop {
            tokio::select! {
                result = &mut restart => { result?; break; }
                _ = heartbeat.tick() => group.board.write_all(&healthy)?,
            }
        }
    }
    let state = inventory(&group.client).await?.groups.remove(0);
    assert_eq!(
        state.state(),
        bello_hardware_api::GroupState::Running,
        "{state:?}"
    );
    group.check_overcurrent().await
}

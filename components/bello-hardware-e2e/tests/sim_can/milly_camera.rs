use super::{ManagedProcess, sim};
use anyhow::{Context, Result, ensure};
use bello_hardware_api::camera::{self, camera_source_service_client::CameraSourceServiceClient};
use serde_yaml::Value;
use std::{
    fs,
    path::{Path, PathBuf},
    time::Duration,
};
use tokio::time::{sleep, timeout};

fn yaml(path: &Path) -> Result<Value> {
    Ok(serde_yaml::from_reader(fs::File::open(path)?)?)
}

fn isolated_profiles(scratch: &Path, grpc: &Path) -> Result<(PathBuf, PathBuf)> {
    let profiles = Path::new(env!("CARGO_MANIFEST_DIR")).join("../bello-sim/config");
    let mut runtime = yaml(&profiles.join("emulator_milly_7dof_gimbal.yaml"))?;
    let model = profiles.join(runtime["model"].as_str().context("model path")?);
    let deployment_path = model.parent().unwrap().join(
        yaml(&model)?["deployment"]
            .as_str()
            .context("deployment path")?,
    );
    let mut deployment = yaml(&deployment_path)?;
    let description = deployment_path.parent().unwrap().join(
        deployment["description"]
            .as_str()
            .context("description path")?,
    );
    deployment["description"] = serde_yaml::to_value(description)?;
    runtime["model"] = serde_yaml::to_value(model)?;
    runtime["pose"]["listen"] = "127.0.0.1:0".into();
    let mut listener = Value::Mapping(Default::default());
    listener["type"] = "unix".into();
    listener["path"] = serde_yaml::to_value(grpc)?;
    deployment["grpc"]["listen"] = Value::Sequence(vec![listener]);
    deployment["cameras"]["stereo"]["socket"] = serde_yaml::to_value(scratch.join("stereo.sock"))?;
    let buses = deployment["bus_transports"]
        .as_mapping_mut()
        .context("Milly CAN buses")?;
    let ports = sim::available_ports::<2>()?;
    ensure!(
        buses.len() == ports.len(),
        "expected two simulated Milly buses"
    );
    for (bus, ports) in buses.values_mut().zip(ports) {
        let allocated: Value = serde_yaml::from_str(&format!("{{ {ports} }}"))?;
        for key in ["daemon_port", "simulator_port"] {
            bus[key] = allocated[key].clone();
        }
    }
    let runtime_path = scratch.join("runtime.yaml");
    let deployment_path = scratch.join("deployment.yaml");
    fs::write(&runtime_path, serde_yaml::to_string(&runtime)?)?;
    fs::write(&deployment_path, serde_yaml::to_string(&deployment)?)?;
    Ok((runtime_path, deployment_path))
}

#[tokio::test]
#[ignore = "requires cargo build -p bello-sim, MuJoCo rendering and GStreamer unixfd"]
async fn rendered_stereo_frame() -> Result<()> {
    let tmp = tempfile::tempdir_in("/tmp")?;
    let scratch = tmp.path();
    let grpc = scratch.join("grpc.sock");
    let (runtime_path, deployment_path) = isolated_profiles(scratch, &grpc)?;
    let daemon_bin = Path::new(env!("CARGO_BIN_EXE_hardwared-e2e-fixture"));
    let mut simulator = ManagedProcess::spawn(
        "bello-sim",
        daemon_bin.with_file_name("bello-sim"),
        [
            Path::new("run"),
            Path::new("--config"),
            &runtime_path,
            Path::new("--deployment"),
            &deployment_path,
        ],
    )?;
    let mut daemon = ManagedProcess::spawn("hardwared", daemon_bin, [&deployment_path])?;

    let (mut client, catalog) = timeout(Duration::from_secs(60), async {
        loop {
            simulator.ensure_running()?;
            daemon.ensure_running()?;
            if let Ok(channel) = camera::connect(&grpc).await {
                let mut client = CameraSourceServiceClient::new(channel)
                    .max_decoding_message_size(camera::MAX_FRAME_MESSAGE_BYTES);
                match client.get_cameras(camera::GetCamerasRequest {}).await {
                    Ok(reply) => return anyhow::Ok((client, reply.into_inner())),
                    Err(error) if error.code() == tonic::Code::Unavailable => {}
                    Err(error) => return Err(error.into()),
                }
            }
            sleep(Duration::from_millis(100)).await;
        }
    })
    .await
    .context("Milly stereo camera did not appear on hardwared")??;
    let [stereo] = catalog.cameras.as_slice() else {
        anyhow::bail!("unexpected Milly cameras: {:?}", catalog.cameras)
    };
    assert_eq!(
        (stereo.name.as_str(), stereo.width, stereo.height),
        ("stereo", 3200, 1200)
    );
    assert_eq!(
        catalog.local_sources["stereo"].layout(),
        camera::CameraLayout::StereoSideBySide
    );
    let frame = timeout(Duration::from_secs(10), async {
        client
            .watch_frames(camera::WatchFramesRequest {
                name: stereo.name.clone(),
                latest_only: true,
            })
            .await?
            .into_inner()
            .message()
            .await?
            .and_then(|reply| reply.frame)
            .context("WatchFrames ended before a stereo frame arrived")
    })
    .await??;
    assert_eq!(frame.name, stereo.name);
    ensure!(
        frame.simulation_time_ns.is_some(),
        "missing simulator timestamp"
    );
    let pixels = image::load_from_memory_with_format(&frame.jpeg, image::ImageFormat::Jpeg)?;
    assert_eq!(
        (pixels.width(), pixels.height()),
        (stereo.width, stereo.height)
    );
    println!(
        "WatchFrames returned {} frame {}: decoded {}x{} JPEG ({} bytes)",
        frame.name,
        frame.sequence,
        pixels.width(),
        pixels.height(),
        frame.jpeg.len()
    );
    Ok(())
}

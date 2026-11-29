#[cfg(all(unix, feature = "cameras"))]
mod capture;
mod frames;
#[cfg(all(unix, feature = "cameras"))]
mod media;

use bello_hardware_api::camera::{
    GetCamerasRequest, GetCamerasResponse, WatchFramesRequest,
    camera_source_service_server::CameraSourceService, config::Source,
};
use frames::Frames;
use std::collections::BTreeMap;
use tokio::sync::watch;
use tonic::{Request, Response, Status};

#[derive(Clone, Default)]
pub(super) struct Cameras {
    by_name: BTreeMap<String, usize>,
    sources: Vec<watch::Receiver<Option<Frames>>>,
}

impl Cameras {
    pub(super) fn start(
        source: Option<Source>,
        shutdown: watch::Receiver<bool>,
    ) -> (Self, tokio::task::JoinSet<()>) {
        #[cfg(all(unix, feature = "cameras"))]
        if let Some(source) = source {
            return capture::start(source, shutdown);
        }
        #[cfg(not(all(unix, feature = "cameras")))]
        let _ = (source, shutdown);
        (Self::default(), tokio::task::JoinSet::new())
    }
}

#[tonic::async_trait]
impl CameraSourceService for Cameras {
    async fn get_cameras(
        &self,
        _: Request<GetCamerasRequest>,
    ) -> Result<Response<GetCamerasResponse>, Status> {
        let mut catalog = GetCamerasResponse::default();
        for source in &self.sources {
            if let Some(frames) = source.borrow().as_ref() {
                frames.append_catalog(&mut catalog);
            }
        }
        if catalog.cameras.is_empty() && !self.sources.is_empty() {
            return Err(Status::unavailable("camera sources are offline"));
        }
        catalog.cameras.sort_by(|a, b| a.name.cmp(&b.name));
        Ok(Response::new(catalog))
    }

    type WatchFramesStream = frames::FrameStream;
    async fn watch_frames(
        &self,
        request: Request<WatchFramesRequest>,
    ) -> Result<Response<Self::WatchFramesStream>, Status> {
        let id = self
            .by_name
            .get(&request.get_ref().name)
            .ok_or_else(|| Status::not_found("unknown camera"))?;
        let frames = self.sources[*id]
            .borrow()
            .clone()
            .ok_or_else(|| Status::unavailable("camera source is offline"))?;
        frames.watch_frames(request)
    }
}

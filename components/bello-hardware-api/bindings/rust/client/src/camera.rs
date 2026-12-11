use bello_hardware_api::hardware_service_client::HardwareServiceClient;
use bello_hardware_api::{GetCamerasRequest, WatchFramesRequest, camera::MAX_FRAME_MESSAGE_BYTES};
use tokio_stream::{Stream, StreamExt};

use crate::{Error, Robot};

pub use bello_hardware_api::{CameraFrame, GetCamerasResponse as CameraCatalog};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FrameMode {
    /// Deliver the current frame immediately, then skip superseded frames.
    Latest,
    /// Deliver subsequent frames in order. Falling behind ends the stream with RESOURCE_EXHAUSTED.
    Ordered,
}

impl Robot {
    /// Lists the currently online cameras and their host-local JPEG sockets, when available.
    pub async fn cameras(&self) -> Result<CameraCatalog, Error> {
        self.reads
            .call(GetCamerasRequest {}, HardwareServiceClient::get_cameras)
            .await
    }

    /// Subscribes to one camera. Drop the returned stream to cancel the subscription.
    pub async fn watch_frames(
        &self,
        name: &str,
        mode: FrameMode,
    ) -> Result<impl Stream<Item = Result<CameraFrame, Error>> + Unpin + Send + use<>, Error> {
        let messages = self
            .reads
            .client
            .clone()
            .max_decoding_message_size(MAX_FRAME_MESSAGE_BYTES)
            .watch_frames(WatchFramesRequest {
                name: name.to_owned(),
                latest_only: mode == FrameMode::Latest,
            })
            .await
            .map_err(|status| Error::CameraStream(Box::new(status)))?
            .into_inner();
        let name = name.to_owned();
        Ok(messages.map(move |message| {
            let frame = message
                .map_err(|status| Error::CameraStream(Box::new(status)))?
                .frame
                .ok_or_else(|| Error::Protocol("camera response contains no frame".into()))?;
            if frame.name != name {
                return Err(Error::Protocol(format!(
                    "expected camera {name:?}, received {:?}",
                    frame.name
                )));
            }
            Ok(frame)
        }))
    }
}

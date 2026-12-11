use std::time::Duration;

use tonic::{Request, Response, Status};

use crate::Error;

#[derive(Clone, Debug)]
pub(crate) struct UnaryClient<C> {
    pub(crate) client: C,
    timeout: Duration,
}

impl<C: Clone> UnaryClient<C> {
    pub(crate) fn new(client: C, timeout: Duration) -> Self {
        Self { client, timeout }
    }

    pub(crate) async fn call<M, R>(
        &self,
        message: M,
        send: impl AsyncFnOnce(&mut C, Request<M>) -> Result<Response<R>, Status>,
    ) -> Result<R, Error> {
        let mut request = Request::new(message);
        request.set_timeout(self.timeout);
        let mut client = self.client.clone();
        tokio::select! {
            // Tonic can report a local transport timeout as CANCELLED at the same instant.
            biased;
            _ = tokio::time::sleep(self.timeout) => Err(Status::deadline_exceeded("RPC deadline exceeded").into()),
            reply = send(&mut client, request) => Ok(reply?.into_inner()),
        }
    }
}

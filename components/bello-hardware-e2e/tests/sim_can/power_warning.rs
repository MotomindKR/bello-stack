use crate::support::power::RunningGroup;
use anyhow::Result;

#[tokio::test]
async fn cog_overcurrent_damps_running_motors_and_revokes_control() -> Result<()> {
    RunningGroup::start(5000, |_| Ok(()))
        .await?
        .check_overcurrent()
        .await
}

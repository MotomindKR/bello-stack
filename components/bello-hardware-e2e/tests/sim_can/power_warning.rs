use crate::support::power::RunningGroup;
use crate::support::sim;
use anyhow::Result;

#[tokio::test]
async fn cog_overcurrent_damps_running_motors_and_revokes_control() -> Result<()> {
    RunningGroup::start(22040, sim::bus(22041, 22042), 5000, |_| Ok(()))
        .await?
        .check_overcurrent()
        .await
}

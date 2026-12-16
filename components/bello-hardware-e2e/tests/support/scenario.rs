use std::time::Duration;

use anyhow::{Context, Result, anyhow, bail};
#[cfg(unix)]
use bello_hardware_api::WatchTelemetryRequest;
use bello_hardware_api::{
    self as proto, DeviceState, GetStateFrameRequest, GetStateFrameResponse, GroupCause,
    GroupState, MotorTarget, hardware_service_client::HardwareServiceClient,
    watch_telemetry_response::Payload,
};
use bello_hardware_client::{CommandFrame, ControlOptions, CoordinateTarget, Robot};
#[cfg(unix)]
use robstride_protocol::{Feedback, FeedbackKind, Frame, MotorParams, feedback_frame};
use tokio::sync::mpsc;
use tokio::task::JoinHandle;
use tokio::time::{Instant, sleep, timeout};
use tokio_stream::wrappers::ReceiverStream;
use tonic::transport::{Channel, Endpoint};

use super::{process::ManagedProcess, python};

const GROUP: &str = "e2e_group";
const MOTORS: [&str; 2] = ["e2e_motor_1", "e2e_motor_2"];
const PROCESS_POLL: Duration = Duration::from_millis(50);

pub type HardwareClient = HardwareServiceClient<Channel>;

pub struct Lease {
    pub group: String,
    pub token: String,
}

pub async fn connect(
    endpoint: &str,
    deadline: Duration,
    hardwared: &mut ManagedProcess,
    emulator: &mut ManagedProcess,
) -> Result<HardwareClient> {
    let endpoint =
        Endpoint::from_shared(endpoint.to_owned())?.connect_timeout(Duration::from_secs(5));
    let deadline = Instant::now() + deadline;
    loop {
        hardwared.ensure_running()?;
        emulator.ensure_running()?;
        let ready = async {
            let client = HardwareServiceClient::new(endpoint.connect().await?);
            inventory(&client).await?;
            anyhow::Ok(client)
        };
        match ready.await {
            Ok(client) => return Ok(client),
            Err(error) if Instant::now() < deadline => {
                let _ = error;
                sleep(Duration::from_millis(20)).await;
            }
            Err(error) => return Err(error).context("connecting to hardwared gRPC service"),
        }
    }
}

pub async fn poll_until<T>(
    duration: Duration,
    mut read: impl AsyncFnMut() -> Result<Option<T>>,
) -> Result<T> {
    timeout(duration, async {
        loop {
            if let Some(value) = read().await? {
                return Ok(value);
            }
            sleep(Duration::from_millis(10)).await;
        }
    })
    .await?
}

pub async fn wait_for_hand(
    client: &mut HardwareClient,
    name: &str,
    stale: bool,
    duration: Duration,
) -> Result<proto::GetHandStateResponse> {
    poll_until(duration, async || {
        let state = client
            .get_hand_state(proto::GetHandStateRequest { name: name.into() })
            .await?
            .into_inner();
        let matches = [&state.positions, &state.faults]
            .into_iter()
            .all(|sample| sample.as_ref().is_some_and(|s| s.stale == stale));
        Ok(matches.then_some(state))
    })
    .await
    .with_context(|| format!("waiting for {name} hand samples with stale={stale}"))
}

#[cfg(unix)]
pub async fn queued_feedback_keeps_its_age(
    endpoint: &str,
    daemon: &mut ManagedProcess,
    emulator: &mut ManagedProcess,
    send_feedback: impl FnOnce([Frame; 2]) -> Result<()>,
) -> Result<()> {
    let deadline = Duration::from_secs(5);
    let mut client = connect(endpoint, deadline, daemon, emulator).await?;
    wait_for_motors_online(&client, deadline, daemon, emulator).await?;
    let lease = acquire(&client, GROUP, "queued-feedback", 10_000).await?;
    require_state(enable(&client, &lease).await?, GroupState::Damped)?;
    let request = state_frame_request(&client).await?;

    let before_pause = Instant::now();
    let captured_before_pause = client
        .get_state_frame(request.clone())
        .await?
        .into_inner()
        .captured_monotonic_ns;
    daemon.suspend()?;
    emulator.stop();
    send_feedback([1, 2].map(|motor_id| {
        feedback_frame(
            253,
            Feedback {
                kind: FeedbackKind::Reply,
                motor_id,
                mode_status: 2,
                fault_bits: 0,
                position: 0.25,
                velocity: 0.0,
                torque: 0.0,
                temperature: 25.0,
            },
            MotorParams::for_model("RS_03", 1).unwrap(),
        )
    }))?;
    let latest_possible_send_ns = captured_before_pause + before_pause.elapsed().as_nanos() as u64;
    let feedback_timeout = Duration::from_millis(super::config::FEEDBACK_TIMEOUT_MS);
    sleep(feedback_timeout * 3).await;
    daemon.resume()?;

    timeout(deadline, async {
        loop {
            let frame = client
                .get_state_frame(request.clone())
                .await?
                .into_inner();
            let group = &frame.groups[0];
            if group.motors.len() == 2 && group.motors.iter().all(|m| m.position.abs() > 0.2) {
                for (slot, motor) in group.motors.iter().enumerate() {
                    assert!(
                        Duration::from_nanos(motor.sample_age_ns) >= feedback_timeout,
                        "queued feedback appeared fresh: slot {slot} age {:?}, timeout {feedback_timeout:?}",
                        Duration::from_nanos(motor.sample_age_ns),
                    );
                    assert!(
                        motor.sample_monotonic_ns <= latest_possible_send_ns,
                        "queued feedback timestamp was later than the last send"
                    );
                }
                if frame.groups[0].state == GroupState::Fault as i32 {
                    assert_eq!(frame.groups[0].cause, GroupCause::StaleFeedback as i32);
                    let ages: Vec<_> = group
                        .motors
                        .iter()
                        .map(|motor| Duration::from_nanos(motor.sample_age_ns))
                        .collect();
                    println!("Queued motor sample ages {ages:?}, group fault StaleFeedback");
                    return Ok(());
                }
            }
            sleep(Duration::from_millis(2)).await;
        }
    })
    .await
    .context("waiting for queued samples and the stale-feedback watchdog")?
}

#[cfg(unix)]
pub async fn run(
    mut client: HardwareClient,
    endpoint: &str,
    timeout_duration: Duration,
    hardwared: &mut ManagedProcess,
    emulator: &mut ManagedProcess,
) -> Result<()> {
    let hardware = inventory(&client).await?;
    let mut telemetry = client
        .watch_telemetry(WatchTelemetryRequest {
            inventory_fingerprint: hardware.inventory_fingerprint,
            groups: vec![GROUP.into()],
            include_motors: true,
            include_groups: true,
            include_health: true,
            include_command_policy_events: true,
            ..Default::default()
        })
        .await?
        .into_inner();

    wait_for_motors_online(&client, timeout_duration, hardwared, emulator).await?;
    run_ergonomic_smoke(endpoint).await?;
    run_python_smoke(endpoint).await?;

    let lease = acquire(&client, GROUP, "bello-hardware-e2e", 10000).await?;

    require_state(enable(&client, &lease).await?, GroupState::Damped)?;
    wait_for_motors_online(&client, timeout_duration, hardwared, emulator).await?;

    require_state(
        start_control(&client, &lease, 200, command()).await?,
        GroupState::Running,
    )?;
    let commands = CommandStream::start(&client, &lease).await?;

    // Suspending the process preserves actuator state while making the test,
    // rather than emulator startup timing, own the feedback-loss phase.
    emulator.suspend()?;
    let feedback_fault = wait_for_fault(
        &mut telemetry,
        timeout_duration,
        GroupState::Fault,
        GroupCause::StaleFeedback,
        hardwared,
        Some(emulator),
    )
    .await?;
    drop(commands);

    emulator.resume()?;
    wait_for_motors_online(&client, timeout_duration, hardwared, emulator).await?;
    require_group_state(&client, GroupState::Fault).await?;

    client
        .renew_lease(proto::RenewLeaseRequest {
            token: lease.token.clone(),
            requested_duration_ms: 10_000,
        })
        .await?;

    require_state(recover(&client, &lease).await?, GroupState::Idle)?;
    require_state(enable(&client, &lease).await?, GroupState::Damped)?;

    require_state(
        start_control(&client, &lease, 200, command()).await?,
        GroupState::Running,
    )?;
    let timeout_commands = CommandStream::start(&client, &lease).await?;
    drop(timeout_commands);
    let timeout_fault = wait_for_fault(
        &mut telemetry,
        timeout_duration,
        GroupState::Damped,
        GroupCause::CommandTimeout,
        hardwared,
        Some(emulator),
    )
    .await?;

    require_state(
        start_control(&client, &lease, 200, command()).await?,
        GroupState::Running,
    )?;
    require_state(stop(&client, &lease).await?, GroupState::Damped)?;
    require_state(enable(&client, &lease).await?, GroupState::Damped)?;
    require_state(disable(&client, &lease).await?, GroupState::Idle)?;
    require_state(
        client
            .release_lease(proto::ReleaseLeaseRequest {
                token: lease.token.clone(),
            })
            .await?
            .into_inner()
            .state(),
        GroupState::Idle,
    )?;

    let expiring = acquire(&client, GROUP, "bello-hardware-e2e-expiry", 300).await?;
    require_state(enable(&client, &expiring).await?, GroupState::Damped)?;
    require_state(
        start_control(&client, &expiring, 200, command()).await?,
        GroupState::Running,
    )?;
    let lease_commands = CommandStream::start(&client, &expiring).await?;
    let lease_fault = wait_for_fault(
        &mut telemetry,
        timeout_duration,
        GroupState::Damped,
        GroupCause::LeaseLoss,
        hardwared,
        Some(emulator),
    )
    .await?;

    hardwared.ensure_running()?;
    emulator.ensure_running()?;
    drop(lease_commands);
    hardwared.interrupt()?;
    wait_for_graceful_shutdown(&mut telemetry, timeout_duration).await?;
    hardwared.stop();
    println!("control and recovery passed: {feedback_fault}; {timeout_fault}; {lease_fault}");
    Ok(())
}

async fn run_python_smoke(endpoint: &str) -> Result<()> {
    let endpoint = endpoint.to_owned();
    tokio::task::spawn_blocking(move || {
        let output = python::command()?
            .arg(python::sdk_package().join("tests/control_smoke.py"))
            .arg(endpoint)
            .output()
            .context("running the Python gRPC smoke client")?;
        if !output.status.success() {
            bail!(
                "Python gRPC smoke client failed with {}: {}",
                output.status,
                String::from_utf8_lossy(&output.stderr).trim()
            );
        }
        Ok(())
    })
    .await
    .context("joining the Python gRPC smoke client")?
}

async fn run_ergonomic_smoke(endpoint: &str) -> Result<()> {
    let robot = Robot::connect(endpoint).await?;
    let group = robot.group(Some(GROUP))?;
    let mut control = group
        .acquire_control(
            ControlOptions::new("bello-hardware-e2e-ergonomic")
                .lease_duration(Duration::from_secs(10))
                .command_validity(Duration::from_millis(200)),
        )
        .await?;
    control.enable().await?;
    control.start(ergonomic_frame(&group, 0.0)?).await?;
    let receipt = control.submit(ergonomic_frame(&group, 0.01)?)?;
    receipt.await?;
    control.damp().await?;
    control.damp().await?;
    control.start(ergonomic_frame(&group, 0.0)?).await?;
    control.disable().await?;
    control.release().await?;
    Ok(())
}

fn ergonomic_frame(
    group: &bello_hardware_client::MotorGroup,
    position: f64,
) -> Result<CommandFrame> {
    let target = CoordinateTarget {
        position,
        kp: 20.0,
        kd: 1.0,
        ..Default::default()
    };
    Ok(group.frame([target; 2])?)
}

pub struct CommandStream(JoinHandle<()>);

impl CommandStream {
    pub async fn start(client: &HardwareClient, lease: &Lease) -> Result<Self> {
        Self::with_commands(client, lease, command()).await
    }

    pub async fn with_commands(
        client: &HardwareClient,
        lease: &Lease,
        targets: Vec<MotorTarget>,
    ) -> Result<Self> {
        let (tx, rx) = mpsc::channel(1);
        tx.send(bind_commands(client, lease).await?).await?;
        let mut replies = client
            .clone()
            .stream_commands(ReceiverStream::new(rx))
            .await?
            .into_inner();
        let mut request = proto::OrderedCommandFrame {
            sequence: 1,
            valid_for_ms: 200,
            targets,
        };
        tx.send(ordered_frame(request.clone())).await?;
        require_accepted(&mut replies, request.sequence).await?;
        Ok(Self(tokio::spawn(async move {
            let mut ticks = tokio::time::interval(Duration::from_millis(20));
            loop {
                ticks.tick().await;
                request.sequence += 1;
                if tx.send(ordered_frame(request.clone())).await.is_err()
                    || require_accepted(&mut replies, request.sequence)
                        .await
                        .is_err()
                {
                    break;
                }
            }
        })))
    }
}

impl Drop for CommandStream {
    fn drop(&mut self) {
        self.0.abort();
    }
}

pub async fn acquire(
    client: &HardwareClient,
    group: &str,
    owner: &str,
    duration_ms: u64,
) -> Result<Lease> {
    let token = client
        .clone()
        .acquire_lease(proto::AcquireLeaseRequest {
            group: group.into(),
            client_name: owner.into(),
            requested_duration_ms: duration_ms,
        })
        .await?
        .into_inner()
        .token;
    Ok(Lease {
        group: group.into(),
        token,
    })
}

pub async fn inventory(client: &HardwareClient) -> Result<proto::ListHardwareResponse> {
    Ok(client
        .clone()
        .list_hardware(bello_hardware_api::ListHardwareRequest {})
        .await?
        .into_inner())
}

pub async fn state_frame_request(client: &HardwareClient) -> Result<GetStateFrameRequest> {
    Ok(GetStateFrameRequest {
        inventory_fingerprint: inventory(client).await?.inventory_fingerprint,
        ..Default::default()
    })
}

pub async fn layout_fingerprint(client: &HardwareClient, group: &str) -> Result<Vec<u8>> {
    Ok(inventory(client)
        .await?
        .groups
        .into_iter()
        .find(|g| g.name == group)
        .with_context(|| format!("missing group {group}"))?
        .layout_fingerprint)
}

pub async fn bind_commands(
    client: &HardwareClient,
    lease: &Lease,
) -> Result<proto::StreamCommandsRequest> {
    Ok(proto::StreamCommandsRequest {
        payload: Some(proto::stream_commands_request::Payload::Bind(
            proto::CommandStreamBinding {
                group: lease.group.clone(),
                lease_token: lease.token.clone(),
                layout_fingerprint: layout_fingerprint(client, &lease.group).await?,
            },
        )),
    })
}

pub fn ordered_frame(frame: proto::OrderedCommandFrame) -> proto::StreamCommandsRequest {
    proto::StreamCommandsRequest {
        payload: Some(proto::stream_commands_request::Payload::Frame(frame)),
    }
}

pub async fn enable(client: &HardwareClient, lease: &Lease) -> Result<GroupState> {
    Ok(client
        .clone()
        .enable_group(proto::EnableGroupRequest {
            layout_fingerprint: layout_fingerprint(client, &lease.group).await?,
            group: lease.group.clone(),
            lease_token: lease.token.clone(),
        })
        .await?
        .into_inner()
        .state())
}

pub async fn recover(client: &HardwareClient, lease: &Lease) -> Result<GroupState> {
    Ok(client
        .clone()
        .recover_group(proto::RecoverGroupRequest {
            group: lease.group.clone(),
            lease_token: lease.token.clone(),
        })
        .await?
        .into_inner()
        .state())
}

pub async fn disable(client: &HardwareClient, lease: &Lease) -> Result<GroupState> {
    Ok(client
        .clone()
        .disable_group(proto::DisableGroupRequest {
            group: lease.group.clone(),
            lease_token: lease.token.clone(),
        })
        .await?
        .into_inner()
        .state())
}

pub async fn stop(client: &HardwareClient, lease: &Lease) -> Result<GroupState> {
    Ok(client
        .clone()
        .stop_control(proto::StopControlRequest {
            group: lease.group.clone(),
            lease_token: lease.token.clone(),
        })
        .await?
        .into_inner()
        .state())
}

pub async fn start_control(
    client: &HardwareClient,
    lease: &Lease,
    valid_for_ms: u64,
    targets: Vec<MotorTarget>,
) -> Result<GroupState> {
    Ok(client
        .clone()
        .start_control(proto::StartControlRequest {
            layout_fingerprint: layout_fingerprint(client, &lease.group).await?,
            group: lease.group.clone(),
            lease_token: lease.token.clone(),
            valid_for_ms,
            targets,
        })
        .await?
        .into_inner()
        .state())
}

fn command() -> Vec<MotorTarget> {
    vec![
        MotorTarget {
            kp: 20.0,
            kd: 1.0,
            ..Default::default()
        };
        MOTORS.len()
    ]
}

async fn wait_for_fault(
    telemetry: &mut tonic::Streaming<proto::WatchTelemetryResponse>,
    duration: Duration,
    expected_state: GroupState,
    expected: GroupCause,
    hardwared: &mut ManagedProcess,
    mut emulator: Option<&mut ManagedProcess>,
) -> Result<String> {
    let deadline = Instant::now() + duration;
    loop {
        let now = Instant::now();
        if now >= deadline {
            bail!("timed out waiting for {expected_state:?} with cause {expected:?}");
        }
        match timeout((deadline - now).min(PROCESS_POLL), telemetry.message()).await {
            Ok(result) => {
                let event =
                    result?.ok_or_else(|| anyhow!("telemetry stream closed before group state"))?;
                if let Some(Payload::Group(group)) = event.payload {
                    if group.state == expected_state as i32 {
                        if group.cause == expected as i32 {
                            return Ok(group.detail);
                        }
                        if expected_state != GroupState::Fault {
                            continue;
                        }
                        bail!(
                            "expected {expected_state:?} with cause {expected:?}, observed cause {}: {}",
                            group.cause,
                            group.detail
                        );
                    }
                    if group.state == GroupState::Fault as i32 {
                        bail!(
                            "expected {expected_state:?} with cause {expected:?}, observed Fault cause {}: {}",
                            group.cause,
                            group.detail
                        );
                    }
                }
            }
            Err(_) => {
                hardwared.ensure_running()?;
                if let Some(emulator) = emulator.as_deref_mut() {
                    emulator.ensure_running()?;
                }
            }
        }
    }
}

async fn wait_for_graceful_shutdown(
    telemetry: &mut tonic::Streaming<proto::WatchTelemetryResponse>,
    duration: Duration,
) -> Result<()> {
    let deadline = Instant::now() + duration;
    let mut saw_group_shutdown = false;
    loop {
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            bail!("timed out waiting for final group telemetry and stream closure");
        }
        match timeout(remaining, telemetry.message()).await?? {
            Some(event) => {
                if let Some(Payload::Group(group)) = event.payload
                    && group.state == GroupState::Shutdown as i32
                {
                    saw_group_shutdown = true;
                }
            }
            None if saw_group_shutdown => return Ok(()),
            None => bail!("telemetry closed before the final group shutdown event"),
        }
    }
}

pub async fn wait_for_motors_online(
    client: &HardwareClient,
    duration: Duration,
    hardwared: &mut ManagedProcess,
    emulator: &mut ManagedProcess,
) -> Result<()> {
    let deadline = Instant::now() + duration;
    loop {
        hardwared.ensure_running()?;
        emulator.ensure_running()?;
        if motors_online(client).await? {
            return Ok(());
        }
        if Instant::now() >= deadline {
            bail!("motors did not become online before the deadline");
        }
        sleep(Duration::from_millis(20)).await;
    }
}

pub async fn motors_online(client: &HardwareClient) -> Result<bool> {
    let inventory = inventory(client).await?;
    Ok(MOTORS.iter().all(|expected| {
        inventory.motors.iter().any(|motor| {
            motor.name == *expected
                && motor
                    .status
                    .as_ref()
                    .is_some_and(|status| status.state == DeviceState::Online as i32)
        })
    }))
}

async fn require_group_state(client: &HardwareClient, expected: GroupState) -> Result<()> {
    let inventory = inventory(client).await?;
    let group = inventory
        .groups
        .iter()
        .find(|group| group.name == GROUP)
        .ok_or_else(|| anyhow!("e2e group is missing from inventory"))?;
    if group.state != expected as i32 {
        bail!("expected state {expected:?}, got {}", group.state);
    }
    Ok(())
}

fn require_state(actual: GroupState, expected: GroupState) -> Result<()> {
    if actual != expected {
        bail!("expected state {expected:?}, got {actual:?}");
    }
    Ok(())
}

pub async fn require_accepted(
    responses: &mut tonic::Streaming<bello_hardware_api::StreamCommandsResponse>,
    sequence: u64,
) -> Result<()> {
    require_command_result(responses, sequence, proto::CommandResult::Accepted).await
}

pub async fn require_command_result(
    responses: &mut tonic::Streaming<bello_hardware_api::StreamCommandsResponse>,
    sequence: u64,
    expected: proto::CommandResult,
) -> Result<()> {
    let response = timeout(Duration::from_secs(1), responses.message())
        .await
        .context("waiting for command acknowledgement")??
        .ok_or_else(|| anyhow!("command response stream closed"))?;
    if response.sequence != sequence || response.result() != expected {
        bail!(
            "command {sequence} expected {expected:?}, received command {} with {:?}: {}",
            response.sequence,
            response.result(),
            response.detail
        );
    }
    Ok(())
}

pub async fn wait_for_frame(
    client: &HardwareClient,
    ready: impl Fn(&GetStateFrameResponse) -> bool,
) -> Result<()> {
    let result = state_frame_when(client, Duration::from_secs(5), |frame| {
        ready(&frame).then_some(())
    })
    .await;
    if result.is_ok() {
        return result;
    }
    let groups = match state_frame_request(client).await {
        Ok(request) => client
            .clone()
            .get_state_frame(request)
            .await
            .map(|frame| format!("{:?}", frame.into_inner().groups))
            .unwrap_or_else(|status| status.to_string()),
        Err(error) => error.to_string(),
    };
    result.with_context(|| format!("last groups: {groups}"))
}

pub async fn state_frame_when<T>(
    client: &HardwareClient,
    duration: Duration,
    read: impl Fn(GetStateFrameResponse) -> Option<T>,
) -> Result<T> {
    let request = state_frame_request(client).await?;
    poll_until(duration, async || {
        match client.clone().get_state_frame(request.clone()).await {
            Ok(frame) => Ok(read(frame.into_inner())),
            Err(status) if status.code() == tonic::Code::FailedPrecondition => Ok(None),
            Err(status) => Err(status.into()),
        }
    })
    .await
}

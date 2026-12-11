use std::collections::VecDeque;
use std::pin::Pin;
use std::sync::atomic::{
    AtomicBool, AtomicI32, AtomicU8, AtomicU32, AtomicU64, AtomicUsize, Ordering,
};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use bello_hardware_api::hardware_service_server::{HardwareService, HardwareServiceServer};
use bello_hardware_api::motor_configuration_service_server::{
    MotorConfigurationService, MotorConfigurationServiceServer,
};
use bello_hardware_api::watch_telemetry_response::Payload;
use bello_hardware_api::*;
use bello_hardware_client::{ConnectOptions, EnumValue, RpcCode};
use bello_hardware_client::{ControlOptions, ControlState, CoordinateTarget, Error, Robot};
use tokio::net::TcpListener;
use tokio::sync::{Notify, oneshot};
use tokio_stream::Stream;
use tokio_stream::wrappers::TcpListenerStream;
use tonic::transport::Server;
use tonic::{Request, Response, Status, Streaming};

const GROUP: &str = "test_group";
const AXES: [&str; 6] = [
    "thumb_pitch",
    "thumb_yaw",
    "index",
    "middle",
    "ring",
    "pinky",
];
const TOKEN: &str = "550e8400-e29b-41d4-a716-446655440000";

type ResponseStream<T> = Pin<Box<dyn Stream<Item = Result<T, Status>> + Send + 'static>>;

#[derive(Clone)]
struct FakeHardware {
    state: Arc<Mutex<Recorded>>,
    settings: Arc<FakeSettings>,
}

struct FakeSettings {
    acquire_expires_ms: AtomicU64,
    renew_delay_ms: AtomicU64,
    renew_started: Notify,
    renew_in_flight: AtomicBool,
    fail_renew: AtomicBool,
    stall_reads: AtomicBool,
    stall_lifecycle: AtomicBool,
    withhold_power: AtomicBool,
    open_power_streams: AtomicUsize,
    group_id: AtomicU32,
    group_layout: AtomicU8,
    group_state: AtomicI32,
    interrupt_telemetry: AtomicBool,
    remap_telemetry: AtomicBool,
    fail_start: AtomicBool,
    close_stream_during_start: AtomicBool,
    reject_commands: AtomicBool,
    wrong_sequence: AtomicBool,
    revoke_commands: AtomicBool,
    next_acknowledgement_pause: Mutex<Option<AcknowledgementPause>>,
}

impl FakeSettings {
    fn group_state(&self) -> GroupState {
        self.group_state.load(Ordering::Relaxed).try_into().unwrap()
    }

    fn set_group_state(&self, state: GroupState) {
        self.group_state.store(state as i32, Ordering::Relaxed);
    }
}

impl Default for FakeHardware {
    fn default() -> Self {
        Self {
            state: Arc::new(Mutex::new(Recorded::default())),
            settings: Arc::new(FakeSettings {
                acquire_expires_ms: AtomicU64::new(10_000),
                renew_delay_ms: AtomicU64::new(0),
                renew_started: Notify::new(),
                renew_in_flight: AtomicBool::new(false),
                fail_renew: AtomicBool::new(false),
                stall_reads: AtomicBool::new(false),
                stall_lifecycle: AtomicBool::new(false),
                withhold_power: AtomicBool::new(false),
                open_power_streams: AtomicUsize::new(0),
                group_id: AtomicU32::new(1),
                group_layout: AtomicU8::new(3),
                group_state: AtomicI32::new(GroupState::Idle as i32),
                interrupt_telemetry: AtomicBool::new(false),
                remap_telemetry: AtomicBool::new(false),
                fail_start: AtomicBool::new(false),
                close_stream_during_start: AtomicBool::new(false),
                reject_commands: AtomicBool::new(false),
                wrong_sequence: AtomicBool::new(false),
                revoke_commands: AtomicBool::new(false),
                next_acknowledgement_pause: Mutex::new(None),
            }),
        }
    }
}

struct AcknowledgementPause {
    received: oneshot::Sender<()>,
    resume: oneshot::Receiver<()>,
}

#[derive(Default)]
struct Recorded {
    acquired: Vec<AcquireLeaseRequest>,
    renewed: Vec<RenewLeaseRequest>,
    released: Vec<ReleaseLeaseRequest>,
    lifecycle: Vec<LifecycleCall>,
    starts: Vec<StartControlRequest>,
    commands: Vec<OrderedCommandFrame>,
    telemetry: Vec<WatchTelemetryRequest>,
    subscription_errors: VecDeque<Status>,
    maintenance_calls: Vec<&'static str>,
    state_frame_requests: Vec<GetStateFrameRequest>,
    state_frame_replies: VecDeque<Result<GetStateFrameResponse, Status>>,
    hand_commands: Vec<SetHandPositionsRequest>,
    deadlines: Vec<(&'static str, Option<Duration>)>,
}

#[derive(Debug, PartialEq, Eq)]
struct LifecycleCall {
    action: &'static str,
    group: String,
    token: String,
}

impl FakeHardware {
    async fn stall_read<M>(&self, request: &Request<M>) -> Result<(), Status> {
        if self.settings.stall_reads.load(Ordering::SeqCst) {
            if !request.metadata().contains_key("grpc-timeout") {
                return Err(Status::invalid_argument("missing read deadline"));
            }
            std::future::pending::<()>().await;
        }
        Ok(())
    }

    fn record_deadline<M>(&self, method: &'static str, request: &Request<M>) {
        self.state
            .lock()
            .unwrap()
            .deadlines
            .push((method, grpc_timeout(request)));
    }

    async fn lifecycle_rpc<M>(&self, method: &'static str, request: &Request<M>) {
        self.record_deadline(method, request);
        if self.settings.stall_lifecycle.load(Ordering::SeqCst) {
            std::future::pending::<()>().await;
        }
    }

    fn power_read(
        &self,
        deadline: Option<Duration>,
        boards: Vec<String>,
        first: WatchTelemetryResponse,
    ) -> Result<Response<ResponseStream<WatchTelemetryResponse>>, Status> {
        if deadline.is_none() {
            return Err(Status::invalid_argument("missing power read deadline"));
        }
        self.settings
            .open_power_streams
            .fetch_add(1, Ordering::SeqCst);
        let open = OpenPowerStream(Arc::clone(&self.settings));
        let withhold = self.settings.withhold_power.load(Ordering::Relaxed);
        Ok(Response::new(Box::pin(async_stream::stream! {
            let _open = open;
            yield Ok::<_, Status>(first);
            tokio::time::sleep(Duration::from_millis(50)).await;
            if !withhold {
                for board_name in boards.into_iter().rev() {
                    yield Ok(WatchTelemetryResponse {
                        monotonic_ns: 48,
                        payload: Some(Payload::PowerBoard(PowerBoardTelemetry {
                            board_name,
                            connection_generation: 2,
                            samples: vec![PowerBoardSample {
                                sequence: 9,
                                sample_age_ms: 20,
                                stale: false,
                                reading: Some(power_board_sample::Reading::Battery(PowerBattery {
                                    voltage_v: 48.0,
                                    current_a: 1.5,
                                    soc_percent: Some(80.0),
                                })),
                            }],
                            ..Default::default()
                        })),
                    });
                }
            }
            std::future::pending::<()>().await;
        })))
    }

    fn record_lifecycle(&self, action: &'static str, group: String, token: String) {
        self.state
            .lock()
            .expect("fake state mutex poisoned")
            .lifecycle
            .push(LifecycleCall {
                action,
                group,
                token,
            });
    }
}

struct OpenPowerStream(Arc<FakeSettings>);

impl Drop for OpenPowerStream {
    fn drop(&mut self) {
        self.0.open_power_streams.fetch_sub(1, Ordering::SeqCst);
    }
}

fn grpc_timeout<M>(request: &Request<M>) -> Option<Duration> {
    let value = request.metadata().get("grpc-timeout")?.to_str().ok()?;
    let (amount, unit) = value.split_at(value.len().checked_sub(1)?);
    let amount: u64 = amount.parse().ok()?;
    Some(match unit {
        "H" => Duration::from_secs(amount * 3600),
        "M" => Duration::from_secs(amount * 60),
        "S" => Duration::from_secs(amount),
        "m" => Duration::from_millis(amount),
        "u" => Duration::from_micros(amount),
        "n" => Duration::from_nanos(amount),
        _ => return None,
    })
}

#[tonic::async_trait]
impl HardwareService for FakeHardware {
    type WatchTelemetryStream = ResponseStream<WatchTelemetryResponse>;
    type StreamCommandsStream = ResponseStream<StreamCommandsResponse>;
    type WatchFramesStream = ResponseStream<WatchFramesResponse>;

    async fn list_hardware(
        &self,
        request: Request<ListHardwareRequest>,
    ) -> Result<Response<ListHardwareResponse>, Status> {
        self.stall_read(&request).await?;
        let remapped = self.settings.remap_telemetry.load(Ordering::Relaxed);
        Ok(Response::new(ListHardwareResponse {
            inventory_fingerprint: vec![4 + u8::from(remapped); 32],
            hands: vec![HandInfo {
                name: "test_hand".into(),
                group: GROUP.into(),
                axes: AXES.map(String::from).into(),
                mode: HandMode::Control.into(),
                ..Default::default()
            }],
            power_boards: ["main_power", "aux_power"]
                .map(|name| PowerBoardInfo {
                    name: name.into(),
                    serial_device: "test_serial".into(),
                    profile: "agx".into(),
                    stale_timeout_ms: 3_000,
                    sync_period_ms: 1_000,
                    status: None,
                })
                .into(),
            buses: vec![BusInfo {
                name: "test_bus".into(),
                transport: "socketcan:vcan-test".into(),
                host_id: 127,
                status: Some(DeviceStatus {
                    state: DeviceState::Online as i32,
                    detail: "bus online".into(),
                    transition_count: 2,
                }),
            }],
            groups: vec![GroupInfo {
                group_id: self.settings.group_id.load(Ordering::Relaxed),
                layout_fingerprint: vec![self.settings.group_layout.load(Ordering::Relaxed); 32],
                name: GROUP.into(),
                control_rate_hz: 250.0,
                state: self.settings.group_state() as i32,
                motors: vec![MotorAddress {
                    bus: "test_bus".into(),
                    id: 1,
                }],
            }],
            motors: vec![MotorInfo {
                motor_id: 1 + u32::from(remapped),
                name: "motor_a".into(),
                coordinate: "coordinate_a".into(),
                group: GROUP.into(),
                address: Some(MotorAddress {
                    bus: "test_bus".into(),
                    id: 1,
                }),
                model: "test_motor".into(),
                firmware_version: None,
                direction: 1,
                status: Some(DeviceStatus {
                    state: DeviceState::Online as i32,
                    detail: "motor online".into(),
                    transition_count: 1,
                }),
                limits: Some(bello_hardware_api::MotorLimits {
                    position_min: -1.0,
                    position_max: 1.0,
                    velocity_min: -2.0,
                    velocity_max: 2.0,
                    torque_min: -3.0,
                    torque_max: 3.0,
                    kp_min: 0.0,
                    kp_max: 100.0,
                    kd_min: 0.0,
                    kd_max: 10.0,
                }),
            }],
            serial_devices: vec![SerialDeviceInfo {
                name: "test_serial".into(),
                port: "/dev/ttyTEST0".into(),
                baud_rate: 921_600,
                status: Some(DeviceStatus {
                    state: DeviceState::Online as i32,
                    detail: "serial online".into(),
                    transition_count: 4,
                }),
            }],
            imus: vec![ImuInfo {
                name: "test_imu".into(),
                serial_device: "test_serial".into(),
                source_frame: "imu_sensor_link".into(),
                output_frame: "imu_link".into(),
                status: Some(DeviceStatus {
                    state: DeviceState::Online as i32,
                    detail: "IMU online".into(),
                    transition_count: 5,
                }),
            }],
        }))
    }

    async fn watch_telemetry(
        &self,
        request: Request<WatchTelemetryRequest>,
    ) -> Result<Response<Self::WatchTelemetryStream>, Status> {
        let deadline = grpc_timeout(&request);
        let filter = request.into_inner();
        let remapped = self.settings.remap_telemetry.load(Ordering::Relaxed);
        assert_eq!(
            filter.inventory_fingerprint,
            vec![4 + u8::from(remapped); 32]
        );
        {
            let mut recorded = self.state.lock().unwrap();
            recorded.telemetry.push(filter.clone());
            if let Some(status) = recorded.subscription_errors.pop_front() {
                return Err(status);
            }
        }
        let group = WatchTelemetryResponse {
            monotonic_ns: 42,
            payload: Some(Payload::Group(GroupTelemetry {
                group_id: 1,
                state: GroupState::Idle as i32,
                ..Default::default()
            })),
        };
        if !filter.power_boards.is_empty() {
            return self.power_read(deadline, filter.power_boards, group);
        }
        let motor = WatchTelemetryResponse {
            monotonic_ns: 43,
            payload: Some(Payload::Motor(MotorTelemetry {
                motor_id: 1 + u32::from(remapped),
                position: 0.25,
                velocity: 0.5,
                temperature: 32.0,
                ..Default::default()
            })),
        };
        let mut events = vec![Ok(group)];
        if filter.include_motors {
            events.push(Ok(motor));
        }
        if filter.include_imu {
            events.push(Ok(WatchTelemetryResponse {
                monotonic_ns: 44,
                payload: Some(Payload::Imu(ImuTelemetry {
                    imu_name: "test_imu".into(),
                    orientation: Some(Quaternion {
                        w: 1.0,
                        ..Default::default()
                    }),
                    angular_velocity: Some(Vector3 {
                        x: 0.1,
                        ..Default::default()
                    }),
                    linear_acceleration: Some(Vector3 {
                        z: 9.81,
                        ..Default::default()
                    }),
                    device_timestamp_ms: 123,
                    sample_age_ms: 4,
                })),
            }));
        }
        if filter.include_health {
            events.push(Ok(WatchTelemetryResponse {
                monotonic_ns: 45,
                payload: Some(Payload::Health(HealthTelemetry {
                    component: "can/test_bus".into(),
                    device_status: Some(DeviceStatus {
                        state: DeviceState::Degraded as i32,
                        detail: "test degradation".into(),
                        transition_count: 3,
                    }),
                    dropped_events: 7,
                })),
            }));
        }
        if filter.include_command_policy_events {
            events.push(Ok(WatchTelemetryResponse {
                monotonic_ns: 46,
                payload: Some(Payload::CommandPolicy(CommandPolicyTelemetry {
                    motor_id: 1 + u32::from(remapped),
                    check: CommandPolicyCheck::Limit as i32,
                    behavior: CommandBehavior::Clamp as i32,
                    detail: "position clamped".into(),
                    command_modified: true,
                    command_rejected: false,
                    fault_response: FaultResponse::Unspecified as i32,
                })),
            }));
        }
        if self
            .settings
            .interrupt_telemetry
            .swap(false, Ordering::Relaxed)
        {
            events.push(Ok(WatchTelemetryResponse {
                monotonic_ns: 47,
                payload: Some(Payload::Health(HealthTelemetry {
                    component: "grpc_telemetry".into(),
                    dropped_events: 3,
                    ..Default::default()
                })),
            }));
            events.push(Err(Status::unavailable("simulated disconnect")));
        }
        Ok(Response::new(Box::pin(tokio_stream::iter(events))))
    }

    async fn get_state_frame(
        &self,
        request: Request<GetStateFrameRequest>,
    ) -> Result<Response<GetStateFrameResponse>, Status> {
        let mut recorded = self.state.lock().unwrap();
        recorded.state_frame_requests.push(request.into_inner());
        recorded
            .state_frame_replies
            .pop_front()
            .unwrap_or_else(|| Err(Status::failed_precondition("missing feedback")))
            .map(Response::new)
    }

    async fn get_hand_state(
        &self,
        request: Request<GetHandStateRequest>,
    ) -> Result<Response<GetHandStateResponse>, Status> {
        self.stall_read(&request).await?;
        match request.into_inner().name.as_str() {
            "test_hand" => {}
            "legacy-daemon" => return Err(Status::unimplemented("hand method unavailable")),
            _ => return Err(Status::not_found("unknown hand")),
        }
        Ok(Response::new(GetHandStateResponse {
            positions: None,
            faults: Some(HandSample {
                values: vec![0, 0, 0, 0, 0, 1],
                received_monotonic_ns: 30,
                stale: true,
            }),
            captured_monotonic_ns: 100,
        }))
    }

    async fn set_hand_positions(
        &self,
        request: Request<SetHandPositionsRequest>,
    ) -> Result<Response<SetHandPositionsResponse>, Status> {
        self.lifecycle_rpc("set_hand_positions", &request).await;
        self.state
            .lock()
            .unwrap()
            .hand_commands
            .push(request.into_inner());
        Ok(Response::new(SetHandPositionsResponse {}))
    }

    async fn get_cameras(
        &self,
        request: Request<GetCamerasRequest>,
    ) -> Result<Response<GetCamerasResponse>, Status> {
        self.stall_read(&request).await?;
        Err(Status::unimplemented("not used by this fake"))
    }

    async fn watch_frames(
        &self,
        request: Request<WatchFramesRequest>,
    ) -> Result<Response<Self::WatchFramesStream>, Status> {
        let request = request.into_inner();
        if !matches!(request.name.as_str(), "stereo" | "side") {
            return Err(Status::not_found("unknown camera"));
        }
        let reply = if request.latest_only {
            Ok(WatchFramesResponse {
                frame: Some(CameraFrame {
                    name: "stereo".into(),
                    sequence: 7,
                    capture_ns: 19,
                    received_ns: 20,
                    jpeg: vec![0xab; 4 * 1024 * 1024 + 1],
                    flags: 1,
                    simulation_time_ns: Some(3),
                }),
            })
        } else {
            Err(Status::resource_exhausted("camera consumer missed frames"))
        };
        Ok(Response::new(Box::pin(tokio_stream::once(reply))))
    }

    async fn acquire_lease(
        &self,
        request: Request<AcquireLeaseRequest>,
    ) -> Result<Response<AcquireLeaseResponse>, Status> {
        self.lifecycle_rpc("acquire", &request).await;
        self.state
            .lock()
            .expect("fake state mutex poisoned")
            .acquired
            .push(request.into_inner());
        Ok(Response::new(AcquireLeaseResponse {
            group: GROUP.into(),
            token: TOKEN.into(),
            expires_in_ms: self.settings.acquire_expires_ms.load(Ordering::Relaxed),
        }))
    }

    async fn renew_lease(
        &self,
        request: Request<RenewLeaseRequest>,
    ) -> Result<Response<RenewLeaseResponse>, Status> {
        self.lifecycle_rpc("renew", &request).await;
        let request = request.into_inner();
        let expires_in_ms = if request.requested_duration_ms == 0 {
            10_000
        } else {
            request.requested_duration_ms
        };
        self.state
            .lock()
            .expect("fake state mutex poisoned")
            .renewed
            .push(request);
        if self.settings.fail_renew.load(Ordering::Relaxed) {
            return Err(Status::unavailable("renewal unavailable"));
        }
        self.settings.renew_in_flight.store(true, Ordering::SeqCst);
        self.settings.renew_started.notify_one();
        tokio::time::sleep(Duration::from_millis(
            self.settings.renew_delay_ms.load(Ordering::Relaxed),
        ))
        .await;
        self.settings.renew_in_flight.store(false, Ordering::SeqCst);
        Ok(Response::new(RenewLeaseResponse {
            group: GROUP.into(),
            token: TOKEN.into(),
            expires_in_ms,
        }))
    }

    async fn release_lease(
        &self,
        request: Request<ReleaseLeaseRequest>,
    ) -> Result<Response<ReleaseLeaseResponse>, Status> {
        self.lifecycle_rpc("release", &request).await;
        self.state
            .lock()
            .expect("fake state mutex poisoned")
            .released
            .push(request.into_inner());
        if self.settings.renew_in_flight.load(Ordering::SeqCst) {
            return Err(Status::aborted("release raced renewal"));
        }
        let state = match self.settings.group_state() {
            GroupState::Running => GroupState::Damped,
            current => current,
        };
        self.settings.set_group_state(state);
        Ok(Response::new(ReleaseLeaseResponse {
            state: state as i32,
        }))
    }

    async fn enable_group(
        &self,
        request: Request<EnableGroupRequest>,
    ) -> Result<Response<EnableGroupResponse>, Status> {
        self.lifecycle_rpc("enable", &request).await;
        let request = request.into_inner();
        assert_eq!(request.layout_fingerprint, vec![3; 32]);
        self.record_lifecycle("enable", request.group, request.lease_token);
        if !matches!(
            self.settings.group_state(),
            GroupState::Idle | GroupState::Damped
        ) {
            return Err(Status::failed_precondition(
                "enable requires Idle or Damped",
            ));
        }
        self.settings.set_group_state(GroupState::Damped);
        Ok(Response::new(EnableGroupResponse {
            state: GroupState::Damped as i32,
        }))
    }

    async fn start_control(
        &self,
        request: Request<StartControlRequest>,
    ) -> Result<Response<StartControlResponse>, Status> {
        self.lifecycle_rpc("start", &request).await;
        let request = request.into_inner();
        assert_eq!(request.layout_fingerprint, vec![3; 32]);
        self.record_lifecycle("start", request.group.clone(), request.lease_token.clone());
        self.state
            .lock()
            .expect("fake state mutex poisoned")
            .starts
            .push(request);
        if self.settings.group_state() != GroupState::Damped {
            return Err(Status::failed_precondition("start requires Damped"));
        }
        self.settings.set_group_state(GroupState::Running);
        if self
            .settings
            .close_stream_during_start
            .load(Ordering::Relaxed)
        {
            tokio::time::sleep(Duration::from_millis(100)).await;
        }
        if self.settings.fail_start.load(Ordering::Relaxed) {
            return Err(Status::unavailable("start response unavailable"));
        }
        Ok(Response::new(StartControlResponse {
            state: GroupState::Running as i32,
        }))
    }

    async fn stop_control(
        &self,
        request: Request<StopControlRequest>,
    ) -> Result<Response<StopControlResponse>, Status> {
        self.lifecycle_rpc("stop", &request).await;
        let request = request.into_inner();
        self.record_lifecycle("stop", request.group, request.lease_token);
        if !matches!(
            self.settings.group_state(),
            GroupState::Running | GroupState::Damped
        ) {
            return Err(Status::failed_precondition(
                "stop requires Running or Damped",
            ));
        }
        self.settings.set_group_state(GroupState::Damped);
        Ok(Response::new(StopControlResponse {
            state: GroupState::Damped as i32,
        }))
    }

    async fn disable_group(
        &self,
        request: Request<DisableGroupRequest>,
    ) -> Result<Response<DisableGroupResponse>, Status> {
        self.lifecycle_rpc("disable", &request).await;
        let request = request.into_inner();
        self.record_lifecycle("disable", request.group, request.lease_token);
        if self.settings.group_state() == GroupState::Fault {
            return Err(Status::failed_precondition(
                "disable is not allowed in Fault",
            ));
        }
        self.settings.set_group_state(GroupState::Idle);
        Ok(Response::new(DisableGroupResponse {
            state: GroupState::Idle as i32,
        }))
    }

    async fn recover_group(
        &self,
        request: Request<RecoverGroupRequest>,
    ) -> Result<Response<RecoverGroupResponse>, Status> {
        self.lifecycle_rpc("recover", &request).await;
        let request = request.into_inner();
        self.record_lifecycle("recover", request.group, request.lease_token);
        self.settings.set_group_state(GroupState::Idle);
        Ok(Response::new(RecoverGroupResponse {
            state: GroupState::Idle as i32,
        }))
    }

    async fn stream_commands(
        &self,
        request: Request<Streaming<StreamCommandsRequest>>,
    ) -> Result<Response<Self::StreamCommandsStream>, Status> {
        self.record_deadline("stream", &request);
        if self
            .settings
            .close_stream_during_start
            .load(Ordering::Relaxed)
        {
            return Ok(Response::new(Box::pin(tokio_stream::empty())));
        }
        let mut requests = request.into_inner();
        let bind = requests
            .message()
            .await?
            .and_then(|message| message.payload);
        let Some(stream_commands_request::Payload::Bind(bind)) = bind else {
            return Err(Status::invalid_argument("expected stream binding"));
        };
        assert_eq!(bind.layout_fingerprint, vec![3; 32]);
        assert_eq!(bind.group, GROUP);
        assert_eq!(bind.lease_token, TOKEN);
        let state = Arc::clone(&self.state);
        let settings = Arc::clone(&self.settings);
        let output = async_stream::try_stream! {
            while let Some(request) = requests.message().await? {
                let command = match request.payload {Some(stream_commands_request::Payload::Frame(frame))=>frame, _=>Err(Status::invalid_argument("expected ordered frame"))?};
                state
                    .lock()
                    .expect("fake state mutex poisoned")
                    .commands
                    .push(command.clone());
                let pause = settings.next_acknowledgement_pause.lock().unwrap().take();
                if let Some(pause) = pause {
                    let _ = pause.received.send(());
                    let _ = pause.resume.await;
                }
                let lease_lost = settings.revoke_commands.load(Ordering::Relaxed);
                let rejected = settings.reject_commands.load(Ordering::Relaxed);
                yield StreamCommandsResponse {
                    sequence: command.sequence + u64::from(settings.wrong_sequence.load(Ordering::Relaxed)),
                    result: if lease_lost {
                        CommandResult::LeaseLost as i32
                    } else if rejected {
                        CommandResult::Unsafe as i32
                    } else {
                        CommandResult::Accepted as i32
                    },
                    detail: if lease_lost {
                        "lease lost".into()
                    } else if rejected {
                        "unsafe target".into()
                    } else {
                        "accepted".into()
                    },
                    state: if lease_lost {
                        GroupState::Damped as i32
                    } else {
                        GroupState::Running as i32
                    },
                };
            }
        };
        Ok(Response::new(Box::pin(output)))
    }
}

#[tokio::test]
async fn frame_stream_rejects_mismatched_camera_name() {
    use bello_hardware_client::FrameMode;
    use tokio_stream::StreamExt;

    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let mut frames = robot.watch_frames("side", FrameMode::Latest).await.unwrap();
    assert!(matches!(frames.next().await, Some(Err(Error::Protocol(_)))));
    assert!(frames.next().await.is_none());
    server.stop().await;
}

#[tokio::test]
async fn frame_stream_preserves_large_frames_and_reports_ordered_delivery_loss() {
    use bello_hardware_client::FrameMode;
    use tokio_stream::StreamExt;

    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let mut preview = robot
        .watch_frames("stereo", FrameMode::Latest)
        .await
        .unwrap();
    let frame = preview.next().await.unwrap().unwrap();
    assert_eq!(frame.name, "stereo");
    assert_eq!(frame.sequence, 7);
    assert_eq!(frame.jpeg, vec![0xab; 4 * 1024 * 1024 + 1]);
    assert_eq!(
        (frame.capture_ns, frame.received_ns, frame.flags),
        (19, 20, 1)
    );
    assert_eq!(frame.simulation_time_ns, Some(3));
    assert!(preview.next().await.is_none());

    let mut recording = robot
        .watch_frames("stereo", FrameMode::Ordered)
        .await
        .unwrap();
    assert!(matches!(
        recording.next().await,
        Some(Err(Error::CameraStream(status))) if status.code() == tonic::Code::ResourceExhausted
    ));
    assert!(recording.next().await.is_none());
    server.stop().await;
}

impl FakeHardware {
    async fn stalled_maintenance<M, R>(
        &self,
        method: &'static str,
        request: Request<M>,
    ) -> Result<Response<R>, Status> {
        if !request.metadata().contains_key("grpc-timeout") {
            return Err(Status::invalid_argument("missing maintenance deadline"));
        }
        self.state.lock().unwrap().maintenance_calls.push(method);
        std::future::pending().await
    }
}

#[tonic::async_trait]
impl MotorConfigurationService for FakeHardware {
    async fn prepare_motor_configuration(
        &self,
        request: Request<PrepareMotorConfigurationRequest>,
    ) -> Result<Response<PrepareMotorConfigurationResponse>, Status> {
        self.stalled_maintenance("prepare", request).await
    }
    async fn get_motor_configuration(
        &self,
        request: Request<GetMotorConfigurationRequest>,
    ) -> Result<Response<GetMotorConfigurationResponse>, Status> {
        self.stalled_maintenance("status", request).await
    }
    async fn commit_motor_configuration(
        &self,
        request: Request<CommitMotorConfigurationRequest>,
    ) -> Result<Response<CommitMotorConfigurationResponse>, Status> {
        self.stalled_maintenance("commit", request).await
    }
    async fn cancel_motor_configuration(
        &self,
        request: Request<CancelMotorConfigurationRequest>,
    ) -> Result<Response<CancelMotorConfigurationResponse>, Status> {
        self.stalled_maintenance("cancel", request).await
    }
}

struct FakeServer {
    endpoint: String,
    state: Arc<Mutex<Recorded>>,
    settings: Arc<FakeSettings>,
    shutdown: Option<oneshot::Sender<()>>,
    worker: tokio::task::JoinHandle<Result<(), tonic::transport::Error>>,
}

impl FakeServer {
    async fn start() -> Self {
        let listener = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("bind fake server");
        let address = listener.local_addr().expect("read fake server address");
        let service = FakeHardware::default();
        let state = Arc::clone(&service.state);
        let settings = Arc::clone(&service.settings);
        let (shutdown, shutdown_rx) = oneshot::channel();
        let worker = tokio::spawn(async move {
            Server::builder()
                .add_service(MotorConfigurationServiceServer::new(service.clone()))
                .add_service(HardwareServiceServer::new(service))
                .serve_with_incoming_shutdown(TcpListenerStream::new(listener), async {
                    let _ = shutdown_rx.await;
                })
                .await
        });
        Self {
            endpoint: format!("http://{address}"),
            state,
            settings,
            shutdown: Some(shutdown),
            worker,
        }
    }

    async fn stop(mut self) {
        if let Some(shutdown) = self.shutdown.take() {
            let _ = shutdown.send(());
        }
        self.worker
            .await
            .expect("join fake server")
            .expect("run fake server");
    }
}

#[tokio::test]
async fn hand_samples_and_one_shot_command_use_the_current_group_lease() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let hand = robot.hands().next().unwrap();
    assert_eq!(hand.axes, AXES);
    assert_eq!(hand.mode(), bello_hardware_client::HandMode::Control);
    let state = robot.hand_state(&hand.name).await.unwrap();
    assert!(state.positions.is_none());
    let faults = state.faults.unwrap();
    assert_eq!(faults.values, [0, 0, 0, 0, 0, 1]);
    assert_eq!(faults.received_monotonic_ns, 30);
    assert!(faults.stale);
    assert_eq!(state.captured_monotonic_ns, 100);
    for (name, expected) in [
        ("missing", RpcCode::NotFound),
        ("legacy-daemon", RpcCode::Unimplemented),
    ] {
        assert_eq!(
            robot.hand_state(name).await.unwrap_err().rpc_code(),
            Some(expected)
        );
    }

    let group = robot.group(Some(&hand.group)).unwrap();
    let mut session = group.acquire_control("test").await.unwrap();
    let positions = [0, 1, 2, 3, 128, 255];
    let valid_for = Duration::from_micros(100_100);
    assert!(matches!(
        session
            .set_hand_positions(&hand.name, positions, valid_for)
            .await,
        Err(Error::InvalidSessionState { .. })
    ));
    let frame = group.frame([CoordinateTarget::default()]).unwrap();
    session.enable().await.unwrap();
    session.start(frame).await.unwrap();
    session
        .set_hand_positions(&hand.name, positions, valid_for)
        .await
        .unwrap();
    session.damp().await.unwrap();
    assert!(matches!(
        session
            .set_hand_positions(&hand.name, positions, valid_for)
            .await,
        Err(Error::InvalidSessionState { .. })
    ));
    session.release().await.unwrap();

    {
        let recorded = server.state.lock().unwrap();
        assert_eq!(recorded.acquired.len(), 1);
        assert_eq!(
            recorded.hand_commands,
            [SetHandPositionsRequest {
                name: hand.name.clone(),
                lease_token: TOKEN.into(),
                positions: positions.into(),
                valid_for_ms: 101,
            }]
        );
    }
    server.stop().await;
}

#[tokio::test]
async fn managed_calls_issue_the_requested_operations() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(server.endpoint.clone())
        .await
        .expect("load robot inventory");
    let group = robot.group(None).expect("resolve the only group");
    assert_eq!(group.layout_fingerprint(), [3; 32]);
    assert!(matches!(
        group
            .acquire_control(ControlOptions::new("policy").expected_layout([8; 32]))
            .await,
        Err(Error::InvalidArgument(_))
    ));
    for timeout in [Duration::ZERO, Duration::MAX] {
        assert!(matches!(
            group
                .acquire_control(ControlOptions::new("policy").rpc_timeout(timeout))
                .await,
            Err(Error::InvalidArgument(_))
        ));
    }
    assert!(server.state.lock().unwrap().acquired.is_empty());
    assert_eq!(
        group.coordinate_names().collect::<Vec<_>>(),
        ["coordinate_a"]
    );
    let bus = robot.buses().next().expect("configured bus");
    assert_eq!(bus.name, "test_bus");
    assert_eq!(bus.transport, "socketcan:vcan-test");
    assert_eq!(bus.host_id, 127);
    assert_eq!(
        bus.status.as_ref().map(|status| status.state()),
        Some(bello_hardware_client::DeviceState::Online)
    );
    let serial = robot
        .serial_devices()
        .next()
        .expect("configured serial device");
    assert_eq!(serial.name, "test_serial");
    assert_eq!(serial.port, "/dev/ttyTEST0");
    assert_eq!(serial.baud_rate, 921_600);
    let imu = robot.imus().next().expect("configured IMU");
    assert_eq!(imu.name, "test_imu");
    assert_eq!(imu.serial_device, "test_serial");
    assert_eq!(imu.source_frame, "imu_sensor_link");
    assert_eq!(imu.output_frame, "imu_link");

    let initial = group
        .frame([CoordinateTarget {
            kp: 20.0,
            kd: 1.0,
            ..Default::default()
        }])
        .expect("build initial frame");
    let next = group
        .frame([CoordinateTarget {
            position: 0.1,
            kp: 20.0,
            kd: 1.0,
            ..Default::default()
        }])
        .expect("build next frame");

    let mut control = group
        .acquire_control(
            ControlOptions::new("ergonomic-test")
                .lease_duration(Duration::from_secs(1))
                .command_validity(Duration::from_micros(1_500)),
        )
        .await
        .expect("acquire control");
    assert_eq!(control.session_state(), ControlState::Ready);
    assert!(matches!(
        control.start(initial.clone()).await,
        Err(Error::InvalidSessionState { .. })
    ));
    assert!(matches!(
        control.submit(next.clone()),
        Err(Error::InvalidSessionState { .. })
    ));
    {
        let recorded = server.state.lock().unwrap();
        assert_eq!(recorded.acquired.len(), 1);
        assert!(recorded.lifecycle.is_empty());
        assert!(recorded.commands.is_empty());
        assert!(recorded.released.is_empty());
    }
    control.enable().await.expect("enable damping");
    assert_eq!(control.session_state(), ControlState::Damped);
    {
        let recorded = server.state.lock().unwrap();
        assert_eq!(recorded.lifecycle.len(), 1);
        assert_eq!(recorded.lifecycle[0].action, "enable");
        assert!(recorded.commands.is_empty());
    }
    control.start(initial).await.expect("start control");
    assert_eq!(control.session_state(), ControlState::Running);
    {
        let recorded = server.state.lock().unwrap();
        assert_eq!(recorded.lifecycle.len(), 2);
        assert_eq!(recorded.lifecycle[1].action, "start");
        assert!(recorded.commands.is_empty());
    }
    control
        .submit(next)
        .unwrap()
        .await
        .expect("acknowledge frame");
    control.damp().await.unwrap();
    control.disable().await.unwrap();
    control.release().await.unwrap();

    {
        let recorded = server.state.lock().expect("fake state mutex poisoned");
        assert_eq!(recorded.starts.len(), 1);
        assert_eq!(recorded.starts[0].targets[0].position, 0.0);
        assert_eq!(recorded.starts[0].valid_for_ms, 2);
        assert_eq!(recorded.commands.len(), 1);
        assert_eq!(recorded.commands[0].targets[0].position, 0.1);
        assert_eq!(
            recorded
                .lifecycle
                .iter()
                .map(|call| call.action)
                .collect::<Vec<_>>(),
            ["enable", "start", "stop", "disable"]
        );
        assert_eq!(recorded.released.len(), 1);
    }

    server.stop().await;
}

#[tokio::test]
async fn refreshing_inventory_updates_new_groups_and_preserves_the_last_successful_snapshot() {
    let server = FakeServer::start().await;
    let mut robot = Robot::connect(&server.endpoint).await.unwrap();
    let original = robot.group(Some(GROUP)).unwrap();
    server.settings.set_group_state(GroupState::Fault);

    robot.refresh_inventory().await.unwrap();
    assert_eq!(original.initial_state().known(), Some(GroupState::Idle));
    assert_eq!(
        robot.group(Some(GROUP)).unwrap().initial_state().known(),
        Some(GroupState::Fault)
    );

    server.stop().await;
    assert!(robot.refresh_inventory().await.is_err());
    assert_eq!(
        robot.group(Some(GROUP)).unwrap().initial_state().known(),
        Some(GroupState::Fault)
    );
}

#[tokio::test]
async fn ergonomic_state_stream_aggregates_events_without_protobuf_matching() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(server.endpoint.clone())
        .await
        .expect("connect robot");
    let mut states = robot
        .watch_latest_state(None)
        .await
        .expect("open robot state stream");
    let state = states
        .changed()
        .await
        .expect("receive state")
        .expect("state event");
    let group = state.group(GROUP).expect("aggregated group state");
    assert_eq!(group.monotonic_ns, 42);
    assert_eq!(
        group.state,
        EnumValue::Known(bello_hardware_client::GroupState::Idle)
    );
    assert!(matches!(
        state.last_change(),
        Some(bello_hardware_client::TelemetryEvent::Group(changed))
            if changed.group == GROUP
    ));
    let state = states
        .changed()
        .await
        .expect("receive motor state")
        .expect("motor state event");
    let coordinate = state
        .coordinate("coordinate_a")
        .expect("aggregated coordinate state");
    assert_eq!(coordinate.position, 0.25);
    assert_eq!(coordinate.temperature, 32.0);
    assert!(matches!(
        state.last_change(),
        Some(bello_hardware_client::TelemetryEvent::Motor(changed))
            if changed.motor == "motor_a"
    ));
    let state = states
        .changed()
        .await
        .expect("receive IMU state")
        .expect("IMU state event");
    let imu = state.imu("test_imu").expect("aggregated IMU state");
    assert_eq!(imu.sample_age, Duration::from_millis(4));
    assert_eq!(imu.linear_acceleration.z, 9.81);
    assert!(matches!(
        state.last_change(),
        Some(bello_hardware_client::TelemetryEvent::Imu(changed))
            if changed.imu == "test_imu"
    ));
    let state = states
        .changed()
        .await
        .expect("receive health state")
        .expect("health state event");
    let health = state.health("can/test_bus").expect("aggregated bus health");
    assert_eq!(health.dropped_events, 7);
    assert_eq!(
        health.status.as_ref().map(|status| status.state()),
        Some(EnumValue::Known(
            bello_hardware_client::DeviceState::Degraded
        ))
    );
    assert_eq!(state.health_snapshots().count(), 1);
    assert!(matches!(
        state.last_change(),
        Some(bello_hardware_client::TelemetryEvent::Health(changed))
            if changed.component == "can/test_bus"
    ));
    let state = states
        .changed()
        .await
        .expect("receive command-policy state")
        .expect("command-policy state event");
    let policies = state.command_policies().collect::<Vec<_>>();
    assert_eq!(policies.len(), 1);
    assert_eq!(
        policies[0].check,
        EnumValue::Known(bello_hardware_client::CommandPolicyCheck::Limit)
    );
    assert_eq!(
        policies[0].behavior,
        EnumValue::Known(bello_hardware_client::CommandBehavior::Clamp)
    );
    assert!(policies[0].command_modified);
    assert!(!policies[0].command_rejected);
    assert!(matches!(
        state.last_change(),
        Some(bello_hardware_client::TelemetryEvent::CommandPolicy(changed))
            if changed.motor == "motor_a"
    ));

    server.stop().await;
}

#[tokio::test]
async fn lifecycle_rpcs_carry_the_control_deadline_but_the_command_stream_does_not() {
    let server = FakeServer::start().await;
    server
        .settings
        .acquire_expires_ms
        .store(200, Ordering::Relaxed);
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let group = robot.group(Some(GROUP)).unwrap();
    let frame = group.frame([CoordinateTarget::default()]).unwrap();
    group
        .acquire_control("default-deadline")
        .await
        .unwrap()
        .release()
        .await
        .unwrap();
    let default = Some(Duration::from_secs(5));
    assert_eq!(
        std::mem::take(&mut server.state.lock().unwrap().deadlines),
        [("acquire", default), ("release", default)]
    );

    let rpc_timeout = Duration::from_secs(7);
    let mut control = group
        .acquire_control(ControlOptions::new("custom-deadline").rpc_timeout(rpc_timeout))
        .await
        .unwrap();
    tokio::time::timeout(
        Duration::from_secs(1),
        server.settings.renew_started.notified(),
    )
    .await
    .expect("automatic renewal");
    control.enable().await.unwrap();
    control.start(frame).await.unwrap();
    control
        .set_hand_positions("test_hand", [0; 6], Duration::from_millis(100))
        .await
        .unwrap();
    control.damp().await.unwrap();
    control.disable().await.unwrap();
    control.recover().await.unwrap();
    control.release().await.unwrap();

    let (stream, lifecycle): (Vec<_>, Vec<_>) =
        std::mem::take(&mut server.state.lock().unwrap().deadlines)
            .into_iter()
            .partition(|(method, _)| *method == "stream");
    assert_eq!(stream, [("stream", None)]);
    assert_eq!(
        lifecycle,
        [
            "acquire",
            "renew",
            "enable",
            "start",
            "set_hand_positions",
            "stop",
            "disable",
            "recover",
            "release",
        ]
        .map(|method| (method, Some(rpc_timeout)))
    );
    server.stop().await;
}

#[tokio::test]
async fn stalled_lifecycle_rpcs_obey_the_control_deadline() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let group = robot.group(Some(GROUP)).unwrap();
    let options = ControlOptions::new("stalled").rpc_timeout(Duration::from_millis(100));
    let stall = |stalled| {
        server
            .settings
            .stall_lifecycle
            .store(stalled, Ordering::SeqCst)
    };

    tokio::time::timeout(Duration::from_secs(3), async {
        stall(true);
        let acquire = group.acquire_control(options.clone()).await.unwrap_err();
        stall(false);
        let mut control = group.acquire_control(options).await.unwrap();
        stall(true);
        for error in [
            acquire,
            control.enable().await.unwrap_err(),
            control.damp().await.unwrap_err(),
            control.disable().await.unwrap_err(),
            control.recover().await.unwrap_err(),
            control.release().await.unwrap_err(),
        ] {
            assert_eq!(error.rpc_code(), Some(RpcCode::DeadlineExceeded), "{error}");
        }
    })
    .await
    .expect("the control deadline must bound stalled lifecycle RPCs");
    server.stop().await;
}

#[tokio::test]
async fn dropping_a_session_releases_its_lease_once() {
    let server = FakeServer::start().await;
    let (control, _) = running_control(&server, ControlOptions::new("dropped")).await;
    drop(control);
    tokio::time::timeout(Duration::from_secs(3), async {
        while server.state.lock().unwrap().released.is_empty() {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    })
    .await
    .expect("dropping a session releases its lease");
    assert_eq!(server.settings.group_state(), GroupState::Damped);

    let (control, _) = running_control(&server, ControlOptions::new("released")).await;
    control.release().await.unwrap();
    tokio::time::sleep(Duration::from_millis(100)).await;
    let released = server.state.lock().unwrap().released.clone();
    assert_eq!(released.len(), 2);
    assert!(released.iter().all(|request| request.token == TOKEN));
    server.stop().await;
}

#[test]
fn dropping_a_session_outside_a_runtime_leaves_the_lease_to_expire() {
    let runtime = tokio::runtime::Runtime::new().unwrap();
    let (server, control) = runtime.block_on(async {
        let server = FakeServer::start().await;
        let robot = Robot::connect(&server.endpoint).await.unwrap();
        let control = robot
            .group(Some(GROUP))
            .unwrap()
            .acquire_control("outside-runtime")
            .await
            .unwrap();
        (server, control)
    });
    drop(control);
    runtime.block_on(async {
        tokio::time::sleep(Duration::from_millis(100)).await;
        assert!(server.state.lock().unwrap().released.is_empty());
        server.stop().await;
    });
}

#[tokio::test]
async fn release_waits_for_automatic_renewal_in_flight() {
    let server = FakeServer::start().await;
    server
        .settings
        .acquire_expires_ms
        .store(40, Ordering::Relaxed);
    server.settings.renew_delay_ms.store(60, Ordering::Relaxed);
    let robot = Robot::connect(server.endpoint.clone())
        .await
        .expect("connect robot");
    let group = robot.group(Some(GROUP)).expect("resolve group");
    let control = group
        .acquire_control(
            ControlOptions::new("automatic-renewal").lease_duration(Duration::from_millis(40)),
        )
        .await
        .expect("acquire control");

    tokio::time::timeout(
        Duration::from_secs(1),
        server.settings.renew_started.notified(),
    )
    .await
    .expect("automatic renewal");
    control.release().await.expect("release after renewal");
    server.stop().await;
}

#[tokio::test]
async fn ergonomic_control_surfaces_automatic_renewal_failure() {
    let server = FakeServer::start().await;
    server
        .settings
        .acquire_expires_ms
        .store(40, Ordering::Relaxed);
    server.settings.fail_renew.store(true, Ordering::Relaxed);
    let robot = Robot::connect(server.endpoint.clone())
        .await
        .expect("connect robot");
    let group = robot.group(Some(GROUP)).expect("resolve group");
    let mut control = group
        .acquire_control(
            ControlOptions::new("failed-renewal").lease_duration(Duration::from_millis(40)),
        )
        .await
        .expect("acquire control");
    let frame = group
        .frame([CoordinateTarget {
            kd: 1.0,
            ..Default::default()
        }])
        .expect("build frame");
    control.enable().await.expect("enable damping");

    tokio::time::timeout(Duration::from_secs(1), async {
        loop {
            if !server
                .state
                .lock()
                .expect("fake state mutex poisoned")
                .renewed
                .is_empty()
            {
                break;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    })
    .await
    .expect("failed renewal attempt");
    tokio::time::sleep(Duration::from_millis(5)).await;

    assert!(matches!(
        control.start(frame).await,
        Err(Error::RenewalFailed { detail, .. }) if detail.contains("renewal unavailable")
    ));
    assert!(server.state.lock().unwrap().starts.is_empty());
    let _ = control.release().await;
    server.stop().await;
}

#[tokio::test]
async fn ergonomic_control_never_retries_after_a_rejected_running_command() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(server.endpoint.clone())
        .await
        .expect("connect robot");
    let group = robot.group(Some(GROUP)).expect("resolve group");
    let frame = || {
        group
            .frame([CoordinateTarget {
                kd: 1.0,
                ..Default::default()
            }])
            .expect("build frame")
    };
    let mut control = group
        .acquire_control("rejection-test")
        .await
        .expect("acquire control");
    control.enable().await.expect("enable damping");
    control.start(frame()).await.expect("start control");
    server
        .settings
        .reject_commands
        .store(true, Ordering::Relaxed);

    assert!(matches!(
        control.submit(frame()).unwrap().await,
        Err(Error::RejectedCommand { .. })
    ));
    assert_eq!(
        control.session_state(),
        bello_hardware_client::ControlState::Uncertain
    );
    assert!(matches!(
        control.submit(frame()),
        Err(Error::InvalidSessionState { .. })
    ));

    control
        .damp()
        .await
        .expect("uncertain control can still request damping");
    assert_eq!(
        control.session_state(),
        bello_hardware_client::ControlState::Damped
    );
    control.release().await.expect("clean up control");
    server.stop().await;
}

fn pause_next_ack(server: &FakeServer) -> (oneshot::Receiver<()>, oneshot::Sender<()>) {
    let (received, observed) = oneshot::channel();
    let (unpause, resume) = oneshot::channel();
    *server.settings.next_acknowledgement_pause.lock().unwrap() =
        Some(AcknowledgementPause { received, resume });
    (observed, unpause)
}

async fn running_control(
    server: &FakeServer,
    options: ControlOptions,
) -> (
    bello_hardware_client::ControlSession,
    bello_hardware_client::CommandFrame,
) {
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let group = robot.group(Some(GROUP)).unwrap();
    let mut control = group.acquire_control(options).await.unwrap();
    let frame = group.frame([CoordinateTarget::default()]).unwrap();
    control.enable().await.unwrap();
    control.start(frame.clone()).await.unwrap();
    (control, frame)
}

#[tokio::test]
async fn failed_renewal_fails_the_pending_command() {
    let server = FakeServer::start().await;
    server
        .settings
        .acquire_expires_ms
        .store(600, Ordering::Relaxed);
    let (mut control, frame) = running_control(
        &server,
        ControlOptions::new("renewal").acknowledgement_timeout(Duration::from_secs(5)),
    )
    .await;
    server.settings.fail_renew.store(true, Ordering::Relaxed);
    let (received, unpause) = pause_next_ack(&server);
    let receipt = control.submit(frame).unwrap();
    received.await.unwrap();
    assert!(matches!(
        tokio::time::timeout(Duration::from_secs(3), receipt).await,
        Ok(Err(Error::RenewalFailed { detail, .. })) if detail.contains("renewal unavailable")
    ));
    assert_eq!(control.session_state(), ControlState::Uncertain);
    drop(unpause);
    let _ = control.release().await;
    server.stop().await;
}

#[tokio::test]
async fn submit_returns_a_receipt_before_acknowledgement() {
    let server = FakeServer::start().await;
    let (mut control, frame) = running_control(&server, ControlOptions::new("submit")).await;
    let (received, unpause) = pause_next_ack(&server);
    let mut receipt = control.submit(frame.clone()).unwrap();
    received.await.unwrap();
    assert!(matches!(control.submit(frame), Err(Error::QueueFull)));
    assert!(
        tokio::time::timeout(Duration::ZERO, &mut receipt)
            .await
            .is_err()
    );
    unpause.send(()).unwrap();
    receipt.await.unwrap();
    control.release().await.unwrap();
    server.stop().await;
}

#[tokio::test]
async fn receipts_bound_inflight_commands_until_ack_even_if_dropped() {
    let server = FakeServer::start().await;
    let (mut control, frame) =
        running_control(&server, ControlOptions::new("receipts").max_pending(2)).await;
    let (received, unpause) = pause_next_ack(&server);
    drop(control.submit(frame.clone()).unwrap());
    received.await.unwrap();
    let second = control.submit(frame.clone()).unwrap();
    assert!(matches!(
        control.submit(frame.clone()),
        Err(Error::QueueFull)
    ));
    unpause.send(()).unwrap();
    second.await.unwrap();
    control.submit(frame).unwrap().await.unwrap();
    assert_eq!(control.session_state(), ControlState::Running);
    let sequences: Vec<_> = server
        .state
        .lock()
        .unwrap()
        .commands
        .iter()
        .map(|c| c.sequence)
        .collect();
    assert_eq!(sequences, [1, 2, 3]);
    control.release().await.unwrap();
    server.stop().await;
}

#[tokio::test]
async fn wrong_acknowledgements_and_revocation_invalidate_managed_control() {
    for revoked in [false, true] {
        let server = FakeServer::start().await;
        let (mut control, frame) = running_control(&server, ControlOptions::new("bad-ack")).await;
        server
            .settings
            .revoke_commands
            .store(revoked, Ordering::Relaxed);
        server
            .settings
            .wrong_sequence
            .store(!revoked, Ordering::Relaxed);
        let error = control.submit(frame.clone()).unwrap().await.unwrap_err();
        if revoked {
            assert!(matches!(
                error,
                Error::RejectedCommand {
                    result: EnumValue::Known(CommandResult::LeaseLost),
                    ..
                }
            ));
        } else {
            assert!(matches!(error, Error::Protocol(_)));
        }
        assert_eq!(control.session_state(), ControlState::Uncertain);
        assert!(matches!(
            control.submit(frame),
            Err(Error::InvalidSessionState { .. })
        ));
        drop(control);
        server.stop().await;
    }
}

#[tokio::test]
async fn dropped_receipt_timeout_invalidates_only_its_stream() {
    let server = FakeServer::start().await;
    let (mut control, frame) = running_control(
        &server,
        ControlOptions::new("deadline").acknowledgement_timeout(Duration::from_millis(100)),
    )
    .await;
    let (received, unpause) = pause_next_ack(&server);
    drop(control.submit(frame.clone()).unwrap());
    received.await.unwrap();
    tokio::time::timeout(Duration::from_secs(5), async {
        while control.session_state() == ControlState::Running {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    })
    .await
    .unwrap();
    assert_eq!(control.session_state(), ControlState::Uncertain);
    assert!(matches!(
        control.submit(frame.clone()),
        Err(Error::InvalidSessionState { .. })
    ));
    control.damp().await.unwrap();
    control.start(frame.clone()).await.unwrap();
    let _ = unpause.send(());
    control.submit(frame).unwrap().await.unwrap();
    assert_eq!(control.session_state(), ControlState::Running);
    let commands = &server
        .state
        .lock()
        .unwrap()
        .commands
        .iter()
        .map(|command| command.sequence)
        .collect::<Vec<_>>();
    assert_eq!(commands, &[1, 2]);
    control.release().await.unwrap();
    server.stop().await;
}

#[tokio::test]
async fn restart_rolls_an_ambiguous_start_back_to_damped() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(server.endpoint.clone())
        .await
        .expect("connect robot");
    let group = robot.group(Some(GROUP)).expect("resolve group");
    let frame = || {
        group
            .frame([CoordinateTarget {
                kd: 1.0,
                ..Default::default()
            }])
            .expect("build frame")
    };
    let mut control = group
        .acquire_control("resume-rollback")
        .await
        .expect("acquire control");

    control.enable().await.expect("enable damping");
    control.start(frame()).await.expect("start control");
    control.damp().await.expect("stop control");
    assert!(matches!(
        control.submit(frame()),
        Err(Error::InvalidSessionState { .. })
    ));
    server.settings.fail_start.store(true, Ordering::Relaxed);
    assert!(control.start(frame()).await.is_err());
    assert_eq!(
        control.session_state(),
        bello_hardware_client::ControlState::Damped
    );
    {
        let recorded = server.state.lock().unwrap();
        assert!(recorded.commands.is_empty());
        assert_eq!(
            recorded
                .lifecycle
                .iter()
                .map(|call| call.action)
                .collect::<Vec<_>>(),
            ["enable", "start", "stop", "start", "stop"]
        );
    }

    control.release().await.expect("shutdown damped control");
    server.stop().await;
}

#[tokio::test]
async fn rejected_disable_leaves_running_control_uncertain() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let group = robot.group(Some(GROUP)).unwrap();
    let mut control = group.acquire_control("rejected-disable").await.unwrap();
    let frame = group.frame([CoordinateTarget::default()]).unwrap();
    control.enable().await.unwrap();
    control.start(frame.clone()).await.unwrap();
    server.settings.set_group_state(GroupState::Fault);

    let error = control.disable().await.unwrap_err();
    assert!(matches!(error, Error::PreconditionFailed(_)));
    assert_eq!(control.session_state(), ControlState::Uncertain);
    assert!(matches!(
        control.submit(frame),
        Err(Error::InvalidSessionState { .. })
    ));
    server.settings.set_group_state(GroupState::Running);
    control.disable().await.unwrap();
    assert_eq!(control.session_state(), ControlState::Ready);
    control.release().await.unwrap();
    server.stop().await;
}

#[tokio::test]
async fn running_control_disables_directly_without_a_damping_stop() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let group = robot.group(Some(GROUP)).unwrap();
    let mut control = group.acquire_control("torque-release").await.unwrap();
    let frame = group.frame([CoordinateTarget::default()]).unwrap();
    control.enable().await.unwrap();
    control.start(frame.clone()).await.unwrap();
    control.submit(frame).unwrap().await.unwrap();
    control.disable().await.unwrap();
    assert_eq!(
        control.session_state(),
        bello_hardware_client::ControlState::Ready
    );
    control.release().await.unwrap();
    {
        let recorded = server.state.lock().unwrap();
        assert_eq!(
            recorded
                .lifecycle
                .iter()
                .map(|call| call.action)
                .collect::<Vec<_>>(),
            ["enable", "start", "disable"]
        );
        assert_eq!(recorded.commands.len(), 1);
        assert_eq!(recorded.released.len(), 1);
    }
    server.stop().await;
}

#[tokio::test]
async fn release_applies_only_the_daemons_lease_loss_reaction() {
    for (before, after) in [
        (GroupState::Idle, GroupState::Idle),
        (GroupState::Damped, GroupState::Damped),
        (GroupState::Running, GroupState::Damped),
        (GroupState::Fault, GroupState::Fault),
    ] {
        let server = FakeServer::start().await;
        let robot = Robot::connect(&server.endpoint).await.unwrap();
        let group = robot.group(Some(GROUP)).unwrap();
        let mut control = group.acquire_control("damping-release").await.unwrap();
        if before != GroupState::Idle {
            control.enable().await.unwrap();
        }
        if matches!(before, GroupState::Running | GroupState::Fault) {
            let frame = group.frame([CoordinateTarget::default()]).unwrap();
            control.start(frame).await.unwrap();
        }
        if before == GroupState::Fault {
            server.settings.set_group_state(GroupState::Fault);
        }
        assert_eq!(server.settings.group_state(), before);
        let lifecycle_calls = server.state.lock().unwrap().lifecycle.len();
        control.release().await.unwrap();
        assert_eq!(server.settings.group_state(), after);
        {
            let recorded = server.state.lock().unwrap();
            assert_eq!(
                recorded.released,
                [ReleaseLeaseRequest {
                    token: TOKEN.into()
                }]
            );
            assert_eq!(recorded.lifecycle.len(), lifecycle_calls);
        }
        server.stop().await;
    }
}

#[tokio::test]
async fn an_already_damped_group_can_be_enabled_and_started_under_a_new_lease() {
    let server = FakeServer::start().await;
    server.settings.set_group_state(GroupState::Damped);
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let group = robot.group(Some(GROUP)).unwrap();
    assert_eq!(group.initial_state().known(), Some(GroupState::Damped));
    let frame = group.frame([CoordinateTarget::default()]).unwrap();
    let mut control = group.acquire_control("damped-group").await.unwrap();
    assert_eq!(control.session_state(), ControlState::Ready);
    control.enable().await.unwrap();
    assert_eq!(control.session_state(), ControlState::Damped);
    control.start(frame).await.unwrap();
    assert_eq!(control.session_state(), ControlState::Running);
    control.release().await.unwrap();
    server.stop().await;
}

#[tokio::test]
async fn closed_command_stream_rolls_start_back_to_damped() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let group = robot.group(Some(GROUP)).unwrap();
    let frame = group
        .frame([CoordinateTarget {
            kd: 1.0,
            ..Default::default()
        }])
        .unwrap();
    let mut control = group.acquire_control("closed-stream").await.unwrap();
    control.enable().await.unwrap();
    server
        .settings
        .close_stream_during_start
        .store(true, Ordering::Relaxed);
    let result = control.start(frame.clone()).await;
    assert!(
        matches!(result, Err(Error::CommandStreamClosed)),
        "{result:?}"
    );
    assert_eq!(control.session_state(), ControlState::Damped);
    assert_eq!(server.settings.group_state(), GroupState::Damped);
    server
        .settings
        .close_stream_during_start
        .store(false, Ordering::Relaxed);
    control.start(frame).await.unwrap();
    control.release().await.unwrap();
    server.stop().await;
}

#[tokio::test]
async fn failed_start_rolls_back_to_damping() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let group = robot.group(Some(GROUP)).unwrap();
    let mut control = group.acquire_control("failed-start-damping").await.unwrap();
    let frame = group
        .frame([CoordinateTarget {
            kd: 1.0,
            ..Default::default()
        }])
        .unwrap();
    control.enable().await.unwrap();
    server.settings.fail_start.store(true, Ordering::Relaxed);
    assert!(matches!(
        control.start(frame).await,
        Err(Error::Unavailable(_))
    ));
    assert_eq!(
        control.session_state(),
        bello_hardware_client::ControlState::Damped
    );
    assert_eq!(server.settings.group_state(), GroupState::Damped);
    control.release().await.unwrap();
    assert!(
        !server
            .state
            .lock()
            .unwrap()
            .lifecycle
            .iter()
            .any(|call| call.action == "disable")
    );
    server.stop().await;
}

fn complete_state_frame() -> GetStateFrameResponse {
    GetStateFrameResponse {
        captured_monotonic_ns: 100,
        oldest_sample_age_ns: 9,
        sample_span_ns: 5,
        groups: vec![StateGroup {
            group_id: 1,
            layout_fingerprint: vec![3; 32],
            motors: vec![StateMotor {
                sample_monotonic_ns: 94,
                sample_age_ns: 6,
                position: 0.25,
                ..Default::default()
            }],
            sample_monotonic_ns: 96,
            sample_age_ns: 4,
            state: GroupState::Idle.into(),
            ..Default::default()
        }],
        imus: vec![StateImu {
            imu_name: "test_imu".into(),
            sample_monotonic_ns: 91,
            sample_age_ns: 9,
            orientation: Some(Quaternion {
                w: 1.0,
                ..Default::default()
            }),
            angular_velocity: Some(Vector3::default()),
            linear_acceleration: Some(Vector3::default()),
            ..Default::default()
        }],
    }
}

#[tokio::test]
async fn state_frame_waits_for_a_complete_selected_snapshot() {
    use bello_hardware_client::StateFrameOptions;
    let server = FakeServer::start().await;
    let robot = Robot::connect(server.endpoint.as_str()).await.unwrap();
    server.state.lock().unwrap().state_frame_replies.extend([
        Err(Status::failed_precondition("starting up")),
        Ok(complete_state_frame()),
    ]);
    let frame = robot
        .state_frame(StateFrameOptions {
            groups: vec![robot.group(Some(GROUP)).unwrap()],
            imus: Some(vec!["test_imu".into()]),
            ..Default::default()
        })
        .await
        .unwrap();
    assert_eq!(frame.groups[0].motors[0].coordinate, "coordinate_a");
    assert_eq!(
        frame.groups[0].motors[0].sample_age,
        Duration::from_nanos(6)
    );
    assert_eq!(frame.groups[0].motors[0].monotonic_ns, 100);
    assert_eq!(frame.groups[0].motors[0].position, 0.25);
    assert_eq!(frame.groups[0].status.group, GROUP);
    assert_eq!(frame.imus[0].orientation.w, 1.0);
    assert_eq!(frame.captured_monotonic_ns, 100);
    assert_eq!(
        (frame.oldest_sample_age, frame.sample_span),
        (Duration::from_nanos(9), Duration::from_nanos(5))
    );
    assert!(frame.round_trip >= Duration::from_millis(10));
    {
        let recorded = server.state.lock().unwrap();
        assert_eq!(recorded.state_frame_requests.len(), 2);
        assert!(
            recorded
                .state_frame_requests
                .iter()
                .all(|req| req.group_ids == [1] && req.imus == ["test_imu"] && !req.exclude_imus)
        );
        assert!(recorded.telemetry.is_empty());
    }
    server.stop().await;
}

#[tokio::test]
async fn state_frame_defaults_to_all_devices_and_can_omit_imus() {
    use bello_hardware_client::StateFrameOptions;
    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let mut without_imus = complete_state_frame();
    without_imus.imus.clear();
    server
        .state
        .lock()
        .unwrap()
        .state_frame_replies
        .extend([Ok(complete_state_frame()), Ok(without_imus)]);

    let all = robot
        .state_frame(StateFrameOptions::default())
        .await
        .unwrap();
    assert_eq!(all.groups[0].status.group, GROUP);
    assert_eq!(all.imus[0].imu, "test_imu");
    let groups_only = robot
        .state_frame(StateFrameOptions {
            imus: Some(Vec::new()),
            ..Default::default()
        })
        .await
        .unwrap();
    assert_eq!(groups_only.groups, all.groups);
    assert!(groups_only.imus.is_empty());
    {
        let recorded = server.state.lock().unwrap();
        let requests = &recorded.state_frame_requests;
        assert!(
            requests
                .iter()
                .all(|req| req.group_ids.is_empty() && req.imus.is_empty())
        );
        assert!(!requests[0].exclude_imus);
        assert!(requests[1].exclude_imus);
    }
    server.stop().await;
}

#[tokio::test]
async fn state_frame_validates_group_connection_and_layout_after_refresh() {
    use bello_hardware_client::StateFrameOptions;
    let server = FakeServer::start().await;
    let mut robot = Robot::connect(&server.endpoint).await.unwrap();
    let original_group = robot.group(None).unwrap();
    let other_connection = Robot::connect(&server.endpoint).await.unwrap();
    let options = |group| StateFrameOptions {
        groups: vec![group],
        ..Default::default()
    };
    assert!(matches!(
        other_connection
            .state_frame(options(original_group.clone()))
            .await,
        Err(Error::InvalidArgument(_))
    ));

    server.settings.group_id.store(2, Ordering::Relaxed);
    robot.refresh_inventory().await.unwrap();
    let mut remapped = complete_state_frame();
    remapped.groups[0].group_id = 2;
    server
        .state
        .lock()
        .unwrap()
        .state_frame_replies
        .push_back(Ok(remapped));

    let frame = robot
        .state_frame(options(original_group.clone()))
        .await
        .unwrap();
    assert_eq!(frame.groups[0].status.group, GROUP);

    server.settings.group_layout.store(6, Ordering::Relaxed);
    robot.refresh_inventory().await.unwrap();
    assert!(matches!(
        robot.state_frame(options(original_group)).await,
        Err(Error::InvalidArgument(_))
    ));
    {
        let recorded = server.state.lock().unwrap();
        assert_eq!(recorded.state_frame_requests.len(), 1);
        assert_eq!(recorded.state_frame_requests[0].group_ids, [2]);
    }
    server.stop().await;
}

#[tokio::test]
async fn state_frame_bounds_wait_and_rejects_invalid_replies() {
    use bello_hardware_client::StateFrameOptions;
    let server = FakeServer::start().await;
    let robot = Robot::connect(server.endpoint.as_str()).await.unwrap();
    let mut incomplete = complete_state_frame();
    incomplete.groups[0].motors.clear();
    let mut stale = complete_state_frame();
    stale.groups[0].layout_fingerprint[0] ^= 1;
    let mut duplicate = complete_state_frame();
    duplicate.groups.push(duplicate.groups[0].clone());
    let mut missing_vector = complete_state_frame();
    missing_vector.imus[0].angular_velocity = None;
    server.state.lock().unwrap().state_frame_replies.extend([
        Ok(incomplete),
        Ok(stale),
        Ok(duplicate),
        Ok(missing_vector),
        Err(Status::unavailable("offline")),
    ]);
    for _ in 0..4 {
        assert!(matches!(
            robot.state_frame(Default::default()).await,
            Err(Error::Protocol(_))
        ));
    }
    assert!(matches!(
        robot.state_frame(Default::default()).await,
        Err(Error::Unavailable(_))
    ));
    assert_eq!(server.state.lock().unwrap().state_frame_requests.len(), 5);
    let options = StateFrameOptions {
        timeout: Duration::from_millis(40),
        ..Default::default()
    };
    assert!(matches!(
        robot.state_frame(options).await,
        Err(Error::StateFrameTimeout)
    ));
    server.stop().await;
}

#[tokio::test]
async fn telemetry_selects_events_preserves_loss_and_reports_reconnect() {
    use bello_hardware_client::{TelemetryEvent, TelemetryKind, TelemetryOptions};
    let server = FakeServer::start().await;
    let robot = Robot::connect(server.endpoint.as_str()).await.unwrap();
    server
        .settings
        .interrupt_telemetry
        .store(true, Ordering::Relaxed);
    let mut stream = robot
        .watch_telemetry(TelemetryOptions {
            kinds: vec![TelemetryKind::Motor],
            groups: vec![GROUP.into()],
            reconnect: Some(Duration::from_millis(1)),
            ..Default::default()
        })
        .await
        .unwrap();
    assert!(
        matches!(stream.next().await.unwrap(), Some(TelemetryEvent::Motor(motor)) if motor.coordinate == "coordinate_a")
    );
    assert!(
        matches!(stream.next().await.unwrap(), Some(TelemetryEvent::Health(health)) if health.dropped_events == 3)
    );
    server
        .settings
        .remap_telemetry
        .store(true, Ordering::Relaxed);
    assert!(matches!(
        stream.next().await.unwrap(),
        Some(TelemetryEvent::Reconnected)
    ));
    assert!(matches!(
        stream.next().await.unwrap(),
        Some(TelemetryEvent::Motor(_))
    ));
    assert!(stream.next().await.unwrap().is_none());
    {
        let recorded = server.state.lock().unwrap();
        assert_eq!(recorded.telemetry.len(), 2);
        assert_eq!(recorded.telemetry[0].inventory_fingerprint, vec![4; 32]);
        assert_eq!(recorded.telemetry[1].inventory_fingerprint, vec![5; 32]);
        assert!(!recorded.telemetry[0].include_imu);
        assert_eq!(recorded.telemetry[0].groups, [GROUP]);
    }
    server.stop().await;
}

#[tokio::test]
async fn power_read_returns_one_snapshot_per_selected_board_and_closes_its_stream() {
    use bello_hardware_client::{PowerReadOptions, PowerReading};

    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let names = |snapshots: &[bello_hardware_client::PowerBoardSnapshot]| {
        snapshots
            .iter()
            .map(|snapshot| snapshot.board.clone())
            .collect::<Vec<_>>()
    };

    let all = tokio::time::timeout(
        Duration::from_secs(3),
        robot.read_power(PowerReadOptions::default()),
    )
    .await
    .expect("the read returns once every board has reported")
    .unwrap();
    assert_eq!(names(&all), ["aux_power", "main_power"]);
    for snapshot in &all {
        assert_eq!(snapshot.connection_generation, 2);
        assert_eq!(snapshot.stale_timeout, Duration::from_secs(3));
        let [sample] = snapshot.samples.as_slice() else {
            panic!("expected one sample from {}", snapshot.board);
        };
        assert_eq!(
            sample.reading,
            PowerReading::Battery(PowerBattery {
                voltage_v: 48.0,
                current_a: 1.5,
                soc_percent: Some(80.0),
            })
        );
        assert!(
            sample.age_at_receipt >= Duration::from_millis(70),
            "{:?}",
            sample.age_at_receipt
        );
    }
    let selected = robot
        .read_power(PowerReadOptions {
            boards: vec!["main_power".into(), "main_power".into()],
            ..Default::default()
        })
        .await
        .unwrap();
    assert_eq!(names(&selected), ["main_power"]);

    for options in [
        PowerReadOptions {
            boards: vec!["missing".into()],
            ..Default::default()
        },
        PowerReadOptions {
            timeout: Duration::ZERO,
            ..Default::default()
        },
        PowerReadOptions {
            timeout: Duration::MAX,
            ..Default::default()
        },
    ] {
        assert!(matches!(
            robot.read_power(options).await,
            Err(Error::InvalidArgument(_))
        ));
    }

    server
        .settings
        .withhold_power
        .store(true, Ordering::Relaxed);
    let error = tokio::time::timeout(
        Duration::from_secs(3),
        robot.read_power(PowerReadOptions {
            timeout: Duration::from_millis(100),
            ..Default::default()
        }),
    )
    .await
    .expect("the timeout bounds a board that never reports")
    .unwrap_err();
    assert_eq!(error.rpc_code(), Some(RpcCode::DeadlineExceeded), "{error}");

    tokio::time::timeout(Duration::from_secs(3), async {
        while server.settings.open_power_streams.load(Ordering::SeqCst) > 0 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    })
    .await
    .expect("every power read closes its stream");
    {
        let recorded = server.state.lock().unwrap();
        let boards = recorded
            .telemetry
            .iter()
            .map(|request| request.power_boards.clone())
            .collect::<Vec<_>>();
        assert_eq!(
            boards,
            [
                vec!["aux_power", "main_power"],
                vec!["main_power"],
                vec!["aux_power", "main_power"],
            ]
        );
        assert!(recorded.telemetry.iter().all(|request| {
            request.include_power_boards
                && !request.include_motors
                && !request.include_imu
                && !request.include_health
                && !request.include_command_policy_events
        }));
    }
    server.stop().await;
}

#[tokio::test]
async fn initial_telemetry_failure_respects_retry_policy() {
    use bello_hardware_client::{TelemetryEvent, TelemetryOptions};

    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    server.state.lock().unwrap().subscription_errors.extend([
        Status::unavailable("disabled retry"),
        Status::invalid_argument("invalid selector"),
        Status::unavailable("starting up"),
        Status::deadline_exceeded("still starting"),
    ]);
    let disabled = TelemetryOptions {
        reconnect: None,
        ..Default::default()
    };
    let error = robot
        .watch_telemetry(disabled)
        .await
        .err()
        .expect("must fail on first rejection");
    assert_eq!(error.rpc_code(), Some(RpcCode::Unavailable));
    let retry = TelemetryOptions {
        reconnect: Some(Duration::from_millis(1)),
        ..Default::default()
    };
    let error = robot
        .watch_telemetry(retry.clone())
        .await
        .err()
        .expect("invalid selector is permanent");
    assert_eq!(error.rpc_code(), Some(RpcCode::InvalidArgument));

    let mut stream = robot.watch_telemetry(retry).await.unwrap();
    assert!(matches!(
        stream.next().await.unwrap(),
        Some(TelemetryEvent::Reconnected)
    ));
    assert!(matches!(
        stream.next().await.unwrap(),
        Some(TelemetryEvent::Group(_))
    ));
    assert_eq!(server.state.lock().unwrap().telemetry.len(), 5);
    server.stop().await;
}

#[tokio::test]
async fn stalled_reads_obey_connection_and_rpc_deadlines() {
    let server = FakeServer::start().await;
    let short = Duration::from_millis(100);
    let options = ConnectOptions::new(&server.endpoint);
    let mut robot = Robot::connect(options.clone().read_timeout(short))
        .await
        .unwrap();
    server.settings.stall_reads.store(true, Ordering::SeqCst);

    tokio::time::timeout(Duration::from_secs(3), async {
        for error in [
            Robot::connect(options.clone().connect_timeout(short))
                .await
                .unwrap_err(),
            Robot::connect(options.read_timeout(short))
                .await
                .unwrap_err(),
            robot.refresh_inventory().await.unwrap_err(),
            robot.cameras().await.unwrap_err(),
            robot.hand_state("test_hand").await.unwrap_err(),
        ] {
            assert_eq!(error.rpc_code(), Some(RpcCode::DeadlineExceeded), "{error}");
        }
    })
    .await
    .expect("SDK deadlines must bound stalled reads");
    server.stop().await;
}

#[tokio::test]
async fn stalled_maintenance_requests_obey_the_deadline_without_replaying_writes() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(
        ConnectOptions::new(&server.endpoint).maintenance_timeout(Duration::from_millis(100)),
    )
    .await
    .unwrap();
    let maintenance = robot.maintenance();
    let run = async move {
        let errors = [
            maintenance
                .prepare("motor_a", MotorConfigurationKind::Zero)
                .await
                .unwrap_err(),
            maintenance.status("op").await.unwrap_err(),
            maintenance.commit("op").await.unwrap_err(),
            maintenance.cancel("op").await.unwrap_err(),
        ];
        for error in errors {
            assert_eq!(error.rpc_code(), Some(RpcCode::DeadlineExceeded), "{error}");
        }
    };
    tokio::time::timeout(Duration::from_secs(3), tokio::spawn(run))
        .await
        .expect("SDK deadline must bound every call")
        .unwrap();
    assert_eq!(
        server.state.lock().unwrap().maintenance_calls,
        ["prepare", "status", "commit", "cancel"]
    );
    server.stop().await;
}

use std::collections::VecDeque;
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use bello_hardware_api::hardware_service_server::{HardwareService, HardwareServiceServer};
use bello_hardware_api::motor_configuration_service_server::{
    MotorConfigurationService, MotorConfigurationServiceServer,
};
use bello_hardware_api::watch_telemetry_response::Payload;
use bello_hardware_api::*;
use bello_hardware_client::{ConnectOptions, EnumValue, RpcCode};
use bello_hardware_client::{
    ControlOptions, ControlState, CoordinateTarget, Error, JointTarget, MotorGains as ShaftGains,
    Robot,
};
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
    interrupt_telemetry: AtomicBool,
    fail_start: AtomicBool,
    close_stream_during_start: AtomicBool,
    reject_commands: AtomicBool,
    wrong_sequence: AtomicBool,
    revoke_commands: AtomicBool,
    next_acknowledgement_pause: Mutex<Option<AcknowledgementPause>>,
    fail_release: AtomicBool,
    faulted: AtomicBool,
    released_damped: AtomicBool,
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
                interrupt_telemetry: AtomicBool::new(false),
                fail_start: AtomicBool::new(false),
                close_stream_during_start: AtomicBool::new(false),
                reject_commands: AtomicBool::new(false),
                wrong_sequence: AtomicBool::new(false),
                revoke_commands: AtomicBool::new(false),
                next_acknowledgement_pause: Mutex::new(None),
                fail_release: AtomicBool::new(false),
                faulted: AtomicBool::new(false),
                released_damped: AtomicBool::new(false),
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
    commands: Vec<StreamCommandsRequest>,
    joint_starts: Vec<StartJointReferenceControlRequest>,
    joint_commands: Vec<StreamJointReferencesRequest>,
    telemetry: Vec<WatchTelemetryRequest>,
    subscription_errors: VecDeque<Status>,
    maintenance_calls: Vec<&'static str>,
    state_frame_requests: Vec<GetStateFrameRequest>,
    state_frame_replies: VecDeque<Result<GetStateFrameResponse, Status>>,
    hand_commands: Vec<SetHandPositionsRequest>,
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

#[tonic::async_trait]
impl HardwareService for FakeHardware {
    type WatchTelemetryStream = ResponseStream<WatchTelemetryResponse>;
    type StreamCommandsStream = ResponseStream<StreamCommandsResponse>;
    type StreamJointReferencesStream = Self::StreamCommandsStream;
    type WatchFramesStream = ResponseStream<WatchFramesResponse>;

    async fn list_hardware(
        &self,
        request: Request<ListHardwareRequest>,
    ) -> Result<Response<ListHardwareResponse>, Status> {
        self.stall_read(&request).await?;
        Ok(Response::new(ListHardwareResponse {
            hands: vec![HandInfo {
                name: "test_hand".into(),
                group: GROUP.into(),
                axes: AXES.map(String::from).into(),
                mode: HandMode::Control.into(),
                ..Default::default()
            }],
            power_boards: vec![],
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
                name: GROUP.into(),
                control_rate_hz: 250.0,
                state: if self.settings.faulted.load(Ordering::Relaxed) {
                    GroupState::Fault
                } else {
                    GroupState::Idle
                } as i32,
                motors: vec![MotorAddress {
                    bus: "test_bus".into(),
                    id: 1,
                }],
                commandable_joints: vec!["joint_a".into()],
            }],
            motors: vec![MotorInfo {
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
        let filter = request.into_inner();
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
                group: GROUP.into(),
                state: GroupState::Idle as i32,
                ..Default::default()
            })),
        };
        let motor = WatchTelemetryResponse {
            monotonic_ns: 43,
            payload: Some(Payload::Motor(MotorTelemetry {
                group: GROUP.into(),
                motor_name: "motor_a".into(),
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
                    group: GROUP.into(),
                    motor_name: "motor_a".into(),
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
        self.state
            .lock()
            .expect("fake state mutex poisoned")
            .released
            .push(request.into_inner());
        if self.settings.renew_in_flight.load(Ordering::SeqCst) {
            return Err(Status::aborted("release raced renewal"));
        }
        if self.settings.fail_release.load(Ordering::Relaxed) {
            return Err(Status::failed_precondition(
                "release reaction entered fault",
            ));
        }
        Ok(Response::new(ReleaseLeaseResponse {
            state: if self.settings.faulted.load(Ordering::Relaxed) {
                GroupState::Fault
            } else if self.settings.released_damped.load(Ordering::Relaxed) {
                GroupState::Damped
            } else {
                GroupState::Idle
            } as i32,
        }))
    }

    async fn enable_group(
        &self,
        request: Request<EnableGroupRequest>,
    ) -> Result<Response<EnableGroupResponse>, Status> {
        let request = request.into_inner();
        self.record_lifecycle("enable", request.group, request.lease_token);
        Ok(Response::new(EnableGroupResponse {
            state: GroupState::Damped as i32,
        }))
    }

    async fn start_control(
        &self,
        request: Request<StartControlRequest>,
    ) -> Result<Response<StartControlResponse>, Status> {
        let request = request.into_inner();
        self.record_lifecycle("start", request.group.clone(), request.lease_token.clone());
        self.state
            .lock()
            .expect("fake state mutex poisoned")
            .starts
            .push(request);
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

    async fn start_joint_reference_control(
        &self,
        request: Request<StartJointReferenceControlRequest>,
    ) -> Result<Response<StartControlResponse>, Status> {
        self.state
            .lock()
            .unwrap()
            .joint_starts
            .push(request.into_inner());
        Ok(Response::new(StartControlResponse {
            state: GroupState::Running as i32,
        }))
    }

    async fn stop_control(
        &self,
        request: Request<StopControlRequest>,
    ) -> Result<Response<StopControlResponse>, Status> {
        let request = request.into_inner();
        self.record_lifecycle("stop", request.group, request.lease_token);
        if self.settings.faulted.load(Ordering::Relaxed) {
            return Err(Status::failed_precondition("stop is not allowed in Fault"));
        }
        Ok(Response::new(StopControlResponse {
            state: GroupState::Damped as i32,
        }))
    }

    async fn disable_group(
        &self,
        request: Request<DisableGroupRequest>,
    ) -> Result<Response<DisableGroupResponse>, Status> {
        let request = request.into_inner();
        self.record_lifecycle("disable", request.group, request.lease_token);
        if self.settings.faulted.load(Ordering::Relaxed) {
            return Err(Status::failed_precondition(
                "disable is not allowed in Fault",
            ));
        }
        Ok(Response::new(DisableGroupResponse {
            state: GroupState::Idle as i32,
        }))
    }

    async fn recover_group(
        &self,
        request: Request<RecoverGroupRequest>,
    ) -> Result<Response<RecoverGroupResponse>, Status> {
        let request = request.into_inner();
        self.record_lifecycle("recover", request.group, request.lease_token);
        Ok(Response::new(RecoverGroupResponse {
            state: GroupState::Idle as i32,
        }))
    }

    async fn stream_joint_references(
        &self,
        request: Request<Streaming<StreamJointReferencesRequest>>,
    ) -> Result<Response<Self::StreamJointReferencesStream>, Status> {
        let mut requests = request.into_inner();
        let state = Arc::clone(&self.state);
        Ok(Response::new(Box::pin(async_stream::try_stream! {
            while let Some(command) = requests.message().await? {
                let ack = StreamCommandsResponse {
                    group: command.group.clone(),
                    sequence: command.sequence,
                    result: CommandResult::Accepted as i32,
                    detail: String::new(),
                    state: GroupState::Running as i32,
                };
                state.lock().unwrap().joint_commands.push(command);
                yield ack;
            }
        })))
    }

    async fn stream_commands(
        &self,
        request: Request<Streaming<StreamCommandsRequest>>,
    ) -> Result<Response<Self::StreamCommandsStream>, Status> {
        if self
            .settings
            .close_stream_during_start
            .load(Ordering::Relaxed)
        {
            return Ok(Response::new(Box::pin(tokio_stream::empty())));
        }
        let mut requests = request.into_inner();
        let state = Arc::clone(&self.state);
        let settings = Arc::clone(&self.settings);
        let output = async_stream::try_stream! {
            while let Some(command) = requests.message().await? {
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
                    group: command.group,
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
                    } else if rejected {
                        GroupState::Fault as i32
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

    let group = robot.group(&hand.group).unwrap();
    let mut session = group.control("test").await.unwrap();
    let positions = [0, 1, 2, 3, 128, 255];
    let valid_for = Duration::from_micros(100_100);
    assert!(matches!(
        session
            .set_hand_positions(&hand.name, positions, valid_for)
            .await,
        Err(Error::InvalidSessionState { .. })
    ));
    let frame = group
        .frame([("coordinate_a", CoordinateTarget::damping(0.0))])
        .unwrap();
    session.start(frame).await.unwrap();
    session
        .set_hand_positions(&hand.name, positions, valid_for)
        .await
        .unwrap();
    session.stop().await.unwrap();
    assert!(matches!(
        session
            .set_hand_positions(&hand.name, positions, valid_for)
            .await,
        Err(Error::InvalidSessionState { .. })
    ));
    session.shutdown().await.unwrap();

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
async fn ergonomic_robot_api_hides_lease_stream_and_acknowledgement_workflow() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(server.endpoint.clone())
        .await
        .expect("load robot inventory");
    let group = robot.group(GROUP).expect("resolve group");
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
        .frame([("coordinate_a", CoordinateTarget::position(0.0, 20.0, 1.0))])
        .expect("build initial frame");
    let next = group
        .frame([("coordinate_a", CoordinateTarget::position(0.1, 20.0, 1.0))])
        .expect("build next frame");

    let mut control = group
        .control(
            ControlOptions::new("ergonomic-test")
                .lease_duration(Duration::from_secs(1))
                .command_validity(Duration::from_micros(1_500)),
        )
        .await
        .expect("acquire control");
    control.start(initial).await.expect("start control");
    control.send(next).await.expect("send accepted frame");
    control.shutdown().await.expect("clean shutdown");

    {
        let recorded = server.state.lock().expect("fake state mutex poisoned");
        assert_eq!(recorded.starts.len(), 1);
        assert_eq!(recorded.starts[0].commands[0].motor_name, "motor_a");
        assert_eq!(recorded.starts[0].valid_for_ms, 2);
        assert_eq!(recorded.commands.len(), 1);
        assert_eq!(recorded.commands[0].commands[0].motor_name, "motor_a");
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
    let original = robot.group(GROUP).unwrap();
    server.settings.faulted.store(true, Ordering::Relaxed);

    robot.refresh_inventory().await.unwrap();
    assert_eq!(original.initial_state().known(), Some(GroupState::Idle));
    assert_eq!(
        robot.group(GROUP).unwrap().initial_state().known(),
        Some(GroupState::Fault)
    );

    server.stop().await;
    assert!(robot.refresh_inventory().await.is_err());
    assert_eq!(
        robot.group(GROUP).unwrap().initial_state().known(),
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
        .watch_state(Default::default())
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
        Some(bello_hardware_client::RobotStateChange::Group(changed))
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
        Some(bello_hardware_client::RobotStateChange::Motor(changed))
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
        Some(bello_hardware_client::RobotStateChange::Imu(changed))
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
        Some(bello_hardware_client::RobotStateChange::Health(changed))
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
        Some(bello_hardware_client::RobotStateChange::CommandPolicy(changed))
            if changed.motor == "motor_a"
    ));

    server.stop().await;
}

#[tokio::test]
async fn shutdown_releases_faulted_group_without_recovering_or_disabling_it() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let group = robot.group(GROUP).unwrap();
    let mut control = group.control("fault-cleanup").await.unwrap();
    let frame = group
        .frame([("coordinate_a", CoordinateTarget::position(0.0, 20.0, 1.0))])
        .unwrap();
    control.start(frame).await.unwrap();
    server.settings.faulted.store(true, Ordering::Relaxed);
    control.shutdown().await.unwrap();
    {
        let recorded = server.state.lock().unwrap();
        assert_eq!(recorded.released.len(), 1);
        assert!(
            !recorded
                .lifecycle
                .iter()
                .any(|call| matches!(call.action, "disable" | "recover"))
        );
    }
    assert!(server.settings.faulted.load(Ordering::Relaxed));
    server.stop().await;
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
    let group = robot.group(GROUP).expect("resolve group");
    let control = group
        .control(ControlOptions::new("automatic-renewal").lease_duration(Duration::from_millis(40)))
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
    let group = robot.group(GROUP).expect("resolve group");
    let mut control = group
        .control(ControlOptions::new("failed-renewal").lease_duration(Duration::from_millis(40)))
        .await
        .expect("acquire control");
    let frame = group
        .frame([("coordinate_a", CoordinateTarget::damping(1.0))])
        .expect("build frame");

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
        Err(Error::RenewalFailed { .. })
    ));
    let _ = control.shutdown().await;
    server.stop().await;
}

#[tokio::test]
async fn ergonomic_control_never_retries_after_a_rejected_running_command() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(server.endpoint.clone())
        .await
        .expect("connect robot");
    let group = robot.group(GROUP).expect("resolve group");
    let frame = || {
        group
            .frame([("coordinate_a", CoordinateTarget::damping(1.0))])
            .expect("build frame")
    };
    let mut control = group
        .control("rejection-test")
        .await
        .expect("acquire control");
    control.start(frame()).await.expect("start control");
    server
        .settings
        .reject_commands
        .store(true, Ordering::Relaxed);

    assert!(matches!(
        control.send(frame()).await,
        Err(Error::RejectedCommand { .. })
    ));
    assert_eq!(
        control.state(),
        bello_hardware_client::ControlState::Uncertain
    );
    assert!(matches!(
        control.send(frame()).await,
        Err(Error::InvalidSessionState { .. })
    ));

    control
        .stop()
        .await
        .expect("uncertain control can still request damping");
    assert_eq!(control.state(), bello_hardware_client::ControlState::Damped);
    control.shutdown().await.expect("clean up control");
    server.stop().await;
}

#[tokio::test]
async fn joint_frames_use_joint_rpcs_and_share_session_lifecycle() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let group = robot.group(GROUP).unwrap();
    assert_eq!(group.commandable_joints(), ["joint_a"]);
    let target = JointTarget::position(0.2)
        .velocity(0.3)
        .torque_feedforward(0.4);
    let gains = [("motor_a", ShaftGains::new(5.0, 1.0))];
    assert!(matches!(
        group.joint_frame([("coordinate_a", target)], gains),
        Err(Error::UnknownCoordinate { .. })
    ));
    assert!(matches!(
        group.joint_frame([("joint_a", target)], [("coordinate_a", gains[0].1)]),
        Err(Error::UnknownCoordinate { .. })
    ));
    assert!(matches!(
        group.joint_frame(
            [("joint_a", target)],
            std::iter::empty::<(&str, ShaftGains)>()
        ),
        Err(Error::IncompleteFrame { .. })
    ));
    let joint_frame = group.joint_frame([("joint_a", target)], gains).unwrap();
    let motor_frame = group
        .frame([("coordinate_a", CoordinateTarget::damping(1.0))])
        .unwrap();
    let mut control = group
        .control(ControlOptions::new("joint-control").command_validity(Duration::from_millis(20)))
        .await
        .unwrap();
    control.start(joint_frame.clone()).await.unwrap();
    assert!(matches!(
        control.send(motor_frame).await,
        Err(Error::InvalidArgument(_))
    ));
    control.send(joint_frame.clone()).await.unwrap();
    control.stop().await.unwrap();
    control.resume(joint_frame.clone()).await.unwrap();
    control.try_submit(joint_frame).unwrap().await.unwrap();
    control.shutdown().await.unwrap();

    {
        let recorded = server.state.lock().unwrap();
        assert!(recorded.starts.is_empty());
        assert!(recorded.commands.is_empty());
        assert_eq!(recorded.joint_starts.len(), 2);
        assert_eq!(recorded.joint_commands.len(), 2);
        let expected = [JointCommand {
            joint_name: "joint_a".into(),
            position: 0.2,
            velocity: 0.3,
            torque_feedforward: 0.4,
        }];
        let expected_gains = [MotorGains {
            motor_name: "motor_a".into(),
            kp: 5.0,
            kd: 1.0,
        }];
        for start in &recorded.joint_starts {
            assert_eq!(start.commands, expected);
            assert_eq!(start.motor_gains, expected_gains);
            assert_eq!(start.group, GROUP);
            assert_eq!(start.lease_token, TOKEN);
            assert_eq!(start.valid_for_ms, 20);
        }
        for (index, command) in recorded.joint_commands.iter().enumerate() {
            assert_eq!(command.sequence, index as u64 + 1);
            assert_eq!(command.lease_token, TOKEN);
            assert_eq!(command.valid_for_ms, 20);
            assert_eq!(command.commands, expected);
            assert_eq!(command.motor_gains, expected_gains);
        }
    }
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
    let group = robot.group(GROUP).unwrap();
    let mut control = group.control(options).await.unwrap();
    let frame = group
        .frame([("coordinate_a", CoordinateTarget::damping(0.0))])
        .unwrap();
    control.start(frame.clone()).await.unwrap();
    (control, frame)
}

#[tokio::test]
async fn receipts_bound_inflight_commands_until_ack_even_if_dropped() {
    let server = FakeServer::start().await;
    let (mut control, frame) =
        running_control(&server, ControlOptions::new("receipts").max_pending(2)).await;
    let (received, unpause) = pause_next_ack(&server);
    drop(control.try_submit(frame.clone()).unwrap());
    received.await.unwrap();
    let second = control.try_submit(frame.clone()).unwrap();
    assert!(matches!(
        control.try_submit(frame.clone()),
        Err(Error::QueueFull)
    ));
    unpause.send(()).unwrap();
    second.await.unwrap();
    control.send(frame).await.unwrap();
    assert_eq!(control.state(), ControlState::Running);
    let sequences: Vec<_> = server
        .state
        .lock()
        .unwrap()
        .commands
        .iter()
        .map(|c| c.sequence)
        .collect();
    assert_eq!(sequences, [1, 2, 3]);
    control.shutdown().await.unwrap();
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
        let error = control
            .try_submit(frame.clone())
            .unwrap()
            .await
            .unwrap_err();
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
        assert_eq!(control.state(), ControlState::Uncertain);
        assert!(matches!(
            control.try_submit(frame),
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
    drop(control.try_submit(frame.clone()).unwrap());
    received.await.unwrap();
    tokio::time::timeout(Duration::from_secs(5), async {
        while control.state() == ControlState::Running {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    })
    .await
    .unwrap();
    assert_eq!(control.state(), ControlState::Uncertain);
    assert!(matches!(
        control.try_submit(frame.clone()),
        Err(Error::InvalidSessionState { .. })
    ));
    control.stop().await.unwrap();
    control.resume(frame.clone()).await.unwrap();
    let _ = unpause.send(());
    control.send(frame).await.unwrap();
    assert_eq!(control.state(), ControlState::Running);
    let commands = &server
        .state
        .lock()
        .unwrap()
        .commands
        .iter()
        .map(|command| command.sequence)
        .collect::<Vec<_>>();
    assert_eq!(commands, &[1, 2]);
    control.shutdown().await.unwrap();
    server.stop().await;
}

#[tokio::test]
async fn ergonomic_resume_rolls_an_ambiguous_start_back_to_damped() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(server.endpoint.clone())
        .await
        .expect("connect robot");
    let group = robot.group(GROUP).expect("resolve group");
    let frame = || {
        group
            .frame([("coordinate_a", CoordinateTarget::damping(1.0))])
            .expect("build frame")
    };
    let mut control = group
        .control("resume-rollback")
        .await
        .expect("acquire control");

    control.start(frame()).await.expect("start control");
    control.stop().await.expect("stop control");
    server.settings.fail_start.store(true, Ordering::Relaxed);
    assert!(control.resume(frame()).await.is_err());
    assert_eq!(control.state(), bello_hardware_client::ControlState::Damped);

    control.shutdown().await.expect("shutdown damped control");
    server.stop().await;
}

#[tokio::test]
async fn rejected_disable_leaves_running_control_uncertain() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let group = robot.group(GROUP).unwrap();
    let mut control = group.control("rejected-disable").await.unwrap();
    let frame = group
        .frame([("coordinate_a", CoordinateTarget::damping(0.0))])
        .unwrap();
    control.start(frame.clone()).await.unwrap();
    server.settings.faulted.store(true, Ordering::Relaxed);

    let error = control.disable().await.unwrap_err();
    assert!(matches!(error, Error::PreconditionFailed(_)));
    assert_eq!(control.state(), ControlState::Uncertain);
    assert!(matches!(
        control.send(frame).await,
        Err(Error::InvalidSessionState { .. })
    ));
    server.settings.faulted.store(false, Ordering::Relaxed);
    control.disable().await.unwrap();
    assert_eq!(control.state(), ControlState::Ready);
    control.release().await.unwrap();
    server.stop().await;
}

#[tokio::test]
async fn running_control_disables_directly_without_a_damping_stop() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let group = robot.group(GROUP).unwrap();
    let mut control = group.control("torque-release").await.unwrap();
    let frame = group
        .frame([("coordinate_a", CoordinateTarget::damping(0.0))])
        .unwrap();
    control.start(frame.clone()).await.unwrap();
    control.send(frame).await.unwrap();
    control.disable().await.unwrap();
    assert_eq!(control.state(), bello_hardware_client::ControlState::Ready);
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
async fn release_preserves_damping_and_fault_without_disable() {
    for faulted in [false, true] {
        let server = FakeServer::start().await;
        let robot = Robot::connect(&server.endpoint).await.unwrap();
        let group = robot.group(GROUP).unwrap();
        let mut control = group.control("damping-release").await.unwrap();
        let frame = group
            .frame([("coordinate_a", CoordinateTarget::damping(1.0))])
            .unwrap();
        control.start(frame).await.unwrap();
        server.settings.faulted.store(faulted, Ordering::Relaxed);
        server
            .settings
            .released_damped
            .store(true, Ordering::Relaxed);
        control.release().await.unwrap();
        {
            let recorded = server.state.lock().unwrap();
            assert_eq!(recorded.released.len(), 1);
            assert!(
                !recorded
                    .lifecycle
                    .iter()
                    .any(|call| matches!(call.action, "disable" | "recover"))
            );
        }
        server.stop().await;
    }
}

#[tokio::test]
async fn closed_command_stream_prevents_start_and_resume() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let group = robot.group(GROUP).unwrap();
    let frame = group
        .frame([("coordinate_a", CoordinateTarget::damping(1.0))])
        .unwrap();
    let mut control = group.control("closed-stream").await.unwrap();
    server
        .settings
        .close_stream_during_start
        .store(true, Ordering::Relaxed);
    for resuming in [false, true] {
        let result = if resuming {
            control.resume(frame.clone()).await
        } else {
            control.start(frame.clone()).await
        };
        assert!(
            matches!(result, Err(Error::CommandStreamClosed)),
            "{result:?}"
        );
        assert_eq!(control.state(), ControlState::Damped);
    }
    server
        .settings
        .close_stream_during_start
        .store(false, Ordering::Relaxed);
    control.resume(frame).await.unwrap();
    control.shutdown().await.unwrap();
    server.stop().await;
}

#[tokio::test]
async fn failed_start_rolls_back_to_damping() {
    let server = FakeServer::start().await;
    let robot = Robot::connect(&server.endpoint).await.unwrap();
    let group = robot.group(GROUP).unwrap();
    let mut control = group.control("failed-start-damping").await.unwrap();
    let frame = group
        .frame([("coordinate_a", CoordinateTarget::damping(1.0))])
        .unwrap();
    server.settings.fail_start.store(true, Ordering::Relaxed);
    assert!(control.start(frame).await.is_err());
    assert_eq!(control.state(), bello_hardware_client::ControlState::Damped);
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
        motors: vec![StateMotor {
            motor_name: "motor_a".into(),
            group: GROUP.into(),
            sample_monotonic_ns: 94,
            sample_age_ns: 6,
            position: 0.25,
            ..Default::default()
        }],
        groups: vec![StateGroup {
            group: GROUP.into(),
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
            groups: vec![GROUP.into()],
            imus: vec!["test_imu".into()],
            ..Default::default()
        })
        .await
        .unwrap();
    assert_eq!(frame.motors[0].coordinate, "coordinate_a");
    assert_eq!(frame.motors[0].sample_age_ns, 6);
    assert_eq!(frame.groups[0].group, GROUP);
    assert_eq!(frame.imus[0].orientation.w, 1.0);
    assert_eq!(frame.captured_monotonic_ns, 100);
    assert_eq!((frame.oldest_sample_age_ns, frame.sample_span_ns), (9, 5));
    assert!(frame.round_trip >= Duration::from_millis(10));
    {
        let recorded = server.state.lock().unwrap();
        assert_eq!(recorded.state_frame_requests.len(), 2);
        assert!(
            recorded
                .state_frame_requests
                .iter()
                .all(|req| req.groups == [GROUP] && req.imus == ["test_imu"])
        );
        assert!(recorded.telemetry.is_empty());
    }
    server.stop().await;
}

#[tokio::test]
async fn state_frame_bounds_wait_and_rejects_invalid_replies() {
    use bello_hardware_client::StateFrameOptions;
    let server = FakeServer::start().await;
    let robot = Robot::connect(server.endpoint.as_str()).await.unwrap();
    let mut incomplete = complete_state_frame();
    incomplete.motors.clear();
    let mut duplicate = complete_state_frame();
    duplicate.groups.push(duplicate.groups[0].clone());
    let mut missing_vector = complete_state_frame();
    missing_vector.imus[0].angular_velocity = None;
    server.state.lock().unwrap().state_frame_replies.extend([
        Ok(incomplete),
        Ok(duplicate),
        Ok(missing_vector),
        Err(Status::unavailable("offline")),
    ]);
    for _ in 0..3 {
        assert!(matches!(
            robot.state_frame(Default::default()).await,
            Err(Error::Protocol(_))
        ));
    }
    assert!(matches!(
        robot.state_frame(Default::default()).await,
        Err(Error::Unavailable(_))
    ));
    assert_eq!(server.state.lock().unwrap().state_frame_requests.len(), 4);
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
            reconnect_delay: Duration::from_millis(1),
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
        assert_eq!(recorded.telemetry[0], recorded.telemetry[1]);
        assert!(!recorded.telemetry[0].include_imu);
        assert_eq!(recorded.telemetry[0].groups, [GROUP]);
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
        Status::unavailable("still starting"),
    ]);
    let disabled = TelemetryOptions {
        reconnect_on_unavailable: false,
        ..Default::default()
    };
    let error = robot
        .watch_telemetry(disabled)
        .await
        .err()
        .expect("must fail on first rejection");
    assert_eq!(error.rpc_code(), Some(RpcCode::Unavailable));
    let retry = TelemetryOptions {
        reconnect_delay: Duration::from_millis(1),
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

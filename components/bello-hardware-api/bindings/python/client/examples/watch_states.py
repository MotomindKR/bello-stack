from bello_hardware import MotorTelemetry, Robot, TelemetryEvent

with (
    Robot.connect("http://127.0.0.1:50051") as robot,
    robot.watch_telemetry(kinds=("motor",)) as events,
):
    for event in events:
        if isinstance(event, TelemetryEvent) and isinstance(event.payload, MotorTelemetry):
            motor = event.payload
            print(f"{motor.motor_name}: {motor.position:.3f} rad, {motor.velocity:.3f} rad/s")

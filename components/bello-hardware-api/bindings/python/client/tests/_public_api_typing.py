from typing_extensions import assert_type

from bello_hardware import (
    CommandReceipt,
    ControlSession,
    ControlState,
    CoordinateTarget,
    HardwareStateFrame,
    Motor,
    MotorGroup,
    MotorLimits,
    Robot,
    TlsCredentials,
)


def check_public_types(robot: Robot, control: ControlSession) -> None:
    assert_type(robot.inventory.motors, tuple[Motor, ...])
    assert_type(robot.inventory.motors[0].limits, MotorLimits)
    assert_type(robot.group("leg"), MotorGroup)
    assert_type(robot.state_frame(groups=[robot.group("leg")], imus=[]), HardwareStateFrame)
    assert_type(robot.group("leg").acquire_control("example"), ControlSession)
    assert_type(control.group, MotorGroup)
    assert_type(control.session_state, ControlState)
    assert_type(control.submit([CoordinateTarget(kd=1.0)]), CommandReceipt)
    assert_type(TlsCredentials.from_files(), TlsCredentials)

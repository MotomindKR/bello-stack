"""Full-stack smoke driver invoked by the Cargo vCAN integration test."""

from __future__ import annotations

import sys

from bello_hardware import CoordinateTarget, Robot


def main(endpoint: str) -> None:
    with Robot.connect(endpoint) as robot:
        group = robot.group("e2e_group")
        state = robot.state_frame(groups=(group,), imus=(), timeout=1.0)
        if {sample.group for sample in state.groups} != {"e2e_group"}:
            raise RuntimeError("state frame does not contain the selected group")
        if {motor.coordinate for motor in state.groups[0].motors} != {
            "e2e_joint_1",
            "e2e_joint_2",
        }:
            raise RuntimeError("state frame does not contain the complete motor group")

        frame = [CoordinateTarget(kp=20.0, kd=1.0) for _ in group.motors]
        next_frame = [CoordinateTarget(position=0.01, kp=20.0, kd=1.0) for _ in group.motors]
        with group.acquire_control(
            "bello-hardware-python-e2e",
            lease_duration=5.0,
            command_validity=0.2,
        ) as control:
            try:
                control.enable()
                control.start(frame)
                control.submit(next_frame).result()
                control.submit(frame).result()
                control.damp()
                control.damp()
                control.start(next_frame)
            finally:
                control.disable()


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("usage: control_smoke.py ENDPOINT")
    main(sys.argv[1])

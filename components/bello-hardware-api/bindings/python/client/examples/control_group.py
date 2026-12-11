from time import sleep

from bello_hardware import CoordinateTarget, Robot

with Robot.connect("http://127.0.0.1:50051") as robot:
    group = robot.group()
    period = 1.0 / group.control_rate_hz
    damping = [CoordinateTarget(kd=1.0) for _ in group.motors]
    with group.acquire_control("python-example") as control:
        try:
            control.enable()
            control.start(damping)
            for _ in range(10):
                sleep(period)
                control.submit(damping).result()
        finally:
            control.disable()

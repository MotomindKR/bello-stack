from bello_hardware import CoordinateTarget, Robot

with Robot.connect("http://127.0.0.1:50051") as robot:
    group = robot.group()
    damping = [CoordinateTarget.damping(kd=1.0) for _ in group.motors]
    with group.control("python-example") as control:
        control.start(damping)
        control.send(damping)

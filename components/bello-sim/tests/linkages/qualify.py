# /// script
# dependencies = ["mujoco==3.17.0", "numpy>=2,<3", "pyyaml>=6,<7"]
# ///
"""Qualify articulated rods using a guided stance and a moving-wrist grasp."""

import argparse
import json
import shutil
import subprocess
import tempfile
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import yaml

CONFIG = Path(__file__).resolve().parents[2] / "config"


def export(sim, profile, path):
    subprocess.run(
        [sim, "check", "--config", profile, "--export-physics", path], check=True
    )
    return path


def home(model):
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, model.key("home").id)
    mj.mj_forward(model, data)
    return data


def servo(model, data, kp, kd):
    """Hold each DC motor at its current position. Inputs are position, velocity, feedforward."""
    model.actuator_gainprm[:, 4] = kp
    model.actuator_gainprm[:, 6] = kd
    data.ctrl[:] = 0
    data.ctrl[model.actuator_ctrladr] = data.actuator_length


def position(model, name):
    return model.actuator_ctrladr[model.actuator(name).id]


class Replay:
    """Record the native servo targets, external wrench and reference state for GPU replay."""

    def __init__(self, path, body):
        self.path = Path(path)
        self.body = body
        self.targets = []
        self.wrenches = []
        self.positions = []

    def step(self, model, data):
        self.targets.append(data.ctrl.copy())
        self.wrenches.append(data.xfrc_applied[self.body].copy())
        mj.mj_step(model, data)
        mj.mj_forward(model, data)
        if (
            any(w.number for w in data.warning)
            or not np.isfinite(data.qpos).all()
            or not np.isfinite(data.qvel).all()
        ):
            raise RuntimeError(f"Invalid native rollout at {data.time:g} s")
        self.positions.append(data.qpos.copy())

    def save(self, model):
        mj.mj_saveModel(model, str(self.path.with_suffix(".mjb")))
        np.savez_compressed(
            self.path.with_suffix(".npz"),
            body=self.body,
            targets=self.targets,
            wrenches=self.wrenches,
            positions=self.positions,
        )


def guided_stance(path):
    model = mj.MjModel.from_xml_path(str(path))
    data = home(model)
    servo(model, data, 80, 2)
    targets = data.ctrl.copy()
    pelvis = model.body("pelvis_link").id
    replay = Replay(path, pelvis)
    initial = data.xpos[pelvis].copy()
    floor = model.geom("floor").id
    sides = ("left", "right")
    soles = {
        i: side
        for side in sides
        for i in range(model.ngeom)
        if model.geom(i).name.startswith(f"{side}_ankle_roll_link_sole")
    }
    support = set()
    other_support = set()
    flight = landed = False
    max_error = 0.0
    dt = model.opt.timestep
    for step in range(round(1.6 / dt)):
        t = step * dt
        # A compliant pelvis guide keeps the body upright. Unload the right foot,
        # then extend both legs and lift the guide for a repeatable takeoff/landing.
        lift = np.sin(np.pi * np.clip((t - 0.3) / 0.6, 0, 1)) ** 2
        jump = np.sin(np.pi * np.clip((t - 1.0) / 0.4, 0, 1)) ** 2
        data.ctrl[:] = targets
        data.ctrl[position(model, "right_knee_joint")] += 1.0 * lift
        data.ctrl[position(model, "right_hip_pitch_joint")] -= 0.6 * lift
        for side in sides:
            data.ctrl[position(model, f"{side}_knee_joint")] -= 0.25 * jump
        target = initial + np.array([0, 0, -0.018 + 0.12 * jump])
        data.xfrc_applied[pelvis, :3] = (
            4800 * (target - data.xpos[pelvis]) - 200 * data.qvel[:3]
        )
        rotation = np.zeros(3)
        mj.mju_quat2Vel(rotation, data.qpos[3:7], 1.0)
        data.xfrc_applied[pelvis, 3:] = -300 * rotation - 25 * data.qvel[3:6]
        replay.step(model, data)
        feet = set()
        wrench = np.zeros(6)
        for i, contact in enumerate(data.contact):
            a, b = contact.geom
            other = b if a == floor else a if b == floor else -1
            if other < 0:
                continue
            mj.mj_contactForce(model, data, i, wrench)
            if wrench[0] <= 0.1:
                continue
            if other in soles:
                feet.add(soles[other])
            else:
                other_support.add(model.geom(other).name)
        if 0.2 < t < 0.95:
            support.add(tuple(sorted(feet)))
        if t > 1.0 and not feet:
            flight = True
        if flight and t > 1.2 and feet:
            landed = True
        equality = data.efc_pos[data.efc_type == mj.mjtConstraint.mjCNSTR_EQUALITY]
        max_error = max(max_error, np.max(abs(equality), initial=0.0))
    replay.save(model)
    if other_support or not (
        {("left", "right"), ("left",)} <= support and flight and landed
    ):
        raise RuntimeError(
            f"Unexpected floor support or missing contact transition: "
            f"{other_support=}, {support=}, {flight=}, {landed=}"
        )
    return max_error


def grasp(path):
    tree = ET.parse(path)
    original = mj.MjModel.from_xml_path(str(path))
    start = home(original)
    face_names = [f"finger_{i}_jaw_contact_face" for i in (1, 2)]
    center = np.mean([start.geom(name).xpos for name in face_names], axis=0)
    wrist = start.body("gripper_base")
    pose = np.r_[center, wrist.xquat]
    workpiece = ET.SubElement(tree.find("worldbody"), "body", name="workpiece")
    ET.SubElement(workpiece, "freejoint")
    # 30 x 18 x 18 mm homogeneous box, 20 g.
    ET.SubElement(
        workpiece,
        "inertial",
        pos="0 0 0",
        mass=".020",
        diaginertia=".00000108 .00000204 .00000204",
    )
    ET.SubElement(
        workpiece,
        "geom",
        name="block",
        type="box",
        size=".015 .009 .009",
        priority="1",
        solref=".003 1",
        solimp=".999 .9999 .0001",
        friction=".7 .005 .0001",
    )
    key = tree.find(".//key[@name='home']")
    key.set("qpos", key.get("qpos") + " " + " ".join(map(str, pose)))
    model = mj.MjModel.from_xml_string(ET.tostring(tree.getroot(), encoding="unicode"))
    data = home(model)
    grip_id = model.actuator("gripper").id
    kp, kd = np.full(model.nactuator, 65.0), np.full(model.nactuator, 2.0)
    kp[grip_id], kd[grip_id] = 20.0, 0.5
    servo(model, data, kp, kd)
    grip_ctrl, wrist_ctrl = position(model, "gripper"), position(model, "joint_6")
    # Static feedforward holds the arm at its loaded home while it closes.
    for axis in range(1, 7):
        name = f"joint_{axis}"
        data.ctrl[position(model, name) + 2] = data.qfrc_bias[
            model.joint(name).dofadr
        ].item()
    block = model.body("workpiece").id
    replay = Replay(path, block)
    block_geom = model.geom("block").id
    jaw_bodies = [model.body(f"finger_{i}").id for i in (1, 2)]
    local_start = wrist.xmat.reshape(3, 3).T @ (center - wrist.xpos)
    forces = np.zeros(6)
    traces = []
    dt = model.opt.timestep
    for step in range(round(2.5 / dt)):
        t = step * dt
        # A loading fixture supports the weight only during approach. After 0.8 s
        # the workpiece is free and the wrist rotates through 0.4 rad while holding it.
        data.xfrc_applied[block, :3] = (
            -model.body_mass[block] * model.opt.gravity if t < 0.8 else 0
        )
        close = min(1.0, t / 0.65, max(0.0, (2.2 - t) / 0.4))
        data.ctrl[grip_ctrl] = -2.2 + 0.75 * (1 - np.cos(np.pi * close))
        rotate = np.clip((t - 0.9) / 0.7, 0, 1)
        data.ctrl[wrist_ctrl] = 0.2 * (1 - np.cos(np.pi * rotate))
        replay.step(model, data)
        normals = np.zeros(2)
        other_support = 0.0
        for i, contact in enumerate(data.contact):
            if block_geom in contact.geom:
                other = next(j for j in contact.geom if j != block_geom)
                mj.mj_contactForce(model, data, i, forces)
                body = int(model.geom_bodyid[other])
                if body in jaw_bodies:
                    normals[jaw_bodies.index(body)] += forces[0]
                else:
                    other_support += forces[0]
        wrist_now = data.body("gripper_base")
        rotation = wrist_now.xmat.reshape(3, 3)
        local = rotation.T @ (data.xpos[block] - wrist_now.xpos)
        gap = rotation[:, 0] @ (
            data.geom(face_names[0]).xpos - data.geom(face_names[1]).xpos
        )
        gap -= sum(model.geom(name).size[0] for name in face_names)
        traces.append(
            [
                t,
                gap,
                *normals,
                np.linalg.norm(local - local_start),
                data.joint("joint_6").qpos.item(),
                other_support,
            ]
        )
    replay.save(model)
    a = np.asarray(traces)
    held = a[(a[:, 0] >= 0.85) & (a[:, 0] < 1.8)]
    if (
        held[:, 2:4].min() <= 0
        or held[:, 6].max() > 1e-5
        or held[:, 4].max() > 0.002
        or np.ptp(held[:, 5]) < 0.25
        or np.max(abs(held[:, 1] - 0.030)) > 0.001
        or a[-1, 1] < 0.095
        or a[-1, 2:4].max() > 1e-4
        or a[-1, 4] < 2 * model.geom("block").size.max()
    ):
        raise RuntimeError(
            f"Failed moving-wrist grasp: held min {held.min(0)}, max {held.max(0)}, release {a[-1]}"
        )
    return {
        "held_gap_mm": float(1e3 * held[:, 1].mean()),
        "max_slip_mm": float(1e3 * held[:, 4].max()),
        "min_force_per_jaw_n": held[:, 2:4].min(0).tolist(),
        "wrist_travel_rad": float(np.ptp(held[:, 5])),
        "released_displacement_mm": float(1e3 * a[-1, 4]),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--sim", type=Path, required=True, help="built bello-sim executable"
    )
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument(
        "--baseline-mini",
        type=Path,
        help="physics XML exported from the original Mini profile",
    )
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    if args.baseline_mini:
        baseline = args.output_dir / "bello_mini-legacy.xml"
        shutil.copyfile(args.baseline_mini, baseline)
        guided_stance(baseline)
    sim = args.sim.resolve()
    mini = export(sim, CONFIG / "bello_mini.yaml", args.output_dir / "bello_mini.xml")
    stock_error_mm = 1000 * guided_stance(mini)
    # Regression guard for the 43 mm separation observed with zero shaft inertia.
    if stock_error_mm >= 0.5:
        raise RuntimeError(
            f"Stock Mini ankle closure error reached {stock_error_mm:.3f} mm"
        )
    profile = yaml.safe_load((CONFIG / "milly.yaml").read_text())
    profile["deployment"] = str((CONFIG / profile["deployment"]).resolve())
    profile["initial_joint_positions"]["gripper"] = -2.2
    with tempfile.TemporaryDirectory() as temp:
        cfg = Path(temp) / "milly.yaml"
        cfg.write_text(yaml.safe_dump(profile))
        milly = export(sim, cfg, args.output_dir / "milly.xml")
    print(
        json.dumps(
            {
                "ankle": {"max_equality_component_mm": stock_error_mm},
                "gripper": grasp(milly),
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()

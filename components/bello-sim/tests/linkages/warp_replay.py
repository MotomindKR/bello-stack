# /// script
# dependencies = ["mujoco-mjx[warp]==3.17.0", "mujoco==3.17.0", "jax[cuda12]", "numpy"]
# ///
"""Time matched CPU-recorded workloads with the NVIDIA MJX-Warp backend."""

import argparse
import json
import time
from importlib.metadata import version
from pathlib import Path

import jax
import jax.numpy as jnp
import mujoco as mj
import numpy as np
from mujoco import mjx


def pose_errors(model, actual, reference):
    joint = mj.mjtJoint
    hinges = model.jnt_qposadr[model.jnt_type == joint.mjJNT_HINGE]
    slides = model.jnt_qposadr[model.jnt_type == joint.mjJNT_SLIDE]
    free = model.jnt_qposadr[model.jnt_type == joint.mjJNT_FREE]
    balls = model.jnt_qposadr[model.jnt_type == joint.mjJNT_BALL]
    xyz = free[:, None] + np.arange(3)
    quaternion = np.r_[free + 3, balls][:, None] + np.arange(4)

    delta = actual - reference
    translation = jnp.maximum(
        jnp.abs(delta[..., slides]).max(initial=0),
        jnp.linalg.norm(delta[..., xyz], axis=-1).max(initial=0),
    )
    a, b = actual[..., quaternion], reference[..., quaternion]
    a = a / jnp.linalg.norm(a, axis=-1, keepdims=True)
    b = b / jnp.linalg.norm(b, axis=-1, keepdims=True)
    # Quaternion signs represent the same orientation. Use the shorter chord.
    chord = jnp.minimum(
        jnp.linalg.norm(a - b, axis=-1), jnp.linalg.norm(a + b, axis=-1)
    ).max(initial=0)
    angle = jnp.maximum(
        jnp.abs(delta[..., hinges]).max(initial=0),
        4 * jnp.arcsin(jnp.minimum(chord / 2, 1)),
    )
    return translation, angle


def run(path, args):
    model = mj.MjModel.from_binary_path(str(path.with_suffix(".mjb")))
    with np.load(path) as replay:
        body = replay["body"].item()
        inputs = jax.device_put(
            (replay["targets"].astype("f"), replay["wrenches"].astype("f"))
        )
        reference = replay["positions"]
    device_model = mjx.put_model(model, impl="warp")
    capacity = args.batch * args.contacts_per_world
    template = mjx.make_data(
        model, impl="warp", naconmax=capacity, njmax=args.constraint_capacity
    )

    def reset(_):
        return mjx.forward(
            device_model, template.replace(qpos=jnp.asarray(model.key("home").qpos))
        )

    initial = jax.jit(jax.vmap(reset))(jnp.arange(args.batch))

    def advance(data, inputs):
        ctrl, wrench = inputs

        def one(world):
            return mjx.step(
                device_model,
                world.replace(
                    ctrl=ctrl, xfrc_applied=world.xfrc_applied.at[body].set(wrench)
                ),
            )

        return jax.vmap(one)(data)

    @jax.jit
    def rollout(initial, inputs, reference=None):
        def step(data, tick):
            data = advance(data, tick[:2])
            if reference is None:
                observation = data.qpos[0]
            else:
                finite = jnp.isfinite(data.qpos).all() & jnp.isfinite(data.qvel).all()
                observation = (*pose_errors(model, data.qpos, tick[2]), finite)
            # Contacts are shared across the batch. Constraints are per world.
            return data, (observation, data._impl.nacon.max(), data._impl.nefc.max())

        ticks = inputs if reference is None else (*inputs, reference)
        data, (observation, contacts, constraints) = jax.lax.scan(step, initial, ticks)
        finite = jnp.isfinite(data.qpos).all()
        if reference is not None:
            translation, angle, state_finite = observation
            observation = jnp.stack([translation.max(), angle.max()])
            finite &= state_finite.all()
        return observation, contacts.max(), constraints.max(), finite

    def checked(result):
        observation, contacts, constraints, finite = map(np.asarray, result)
        if (
            not finite
            or not np.isfinite(observation).all()
            or contacts >= capacity
            or constraints >= args.constraint_capacity
        ):
            raise ValueError(
                f"invalid rollout or exhausted buffers: {finite=}, {contacts=}, {constraints=}"
            )
        return observation, int(contacts), int(constraints)

    times = []
    peak_contacts = peak_constraints = 0
    for repeat in range(args.repeats + 1):
        # The first run compiles and warms the timed workload.
        start = time.perf_counter()
        result = jax.block_until_ready(rollout(initial, inputs))
        if repeat:
            times.append(time.perf_counter() - start)
        positions, contacts, constraints = checked(result)
        if contacts == 0 or np.max(np.ptp(positions, axis=0)) < 1e-3:
            raise ValueError("replay produced no contacts or motion")
        peak_contacts = max(peak_contacts, contacts)
        peak_constraints = max(peak_constraints, constraints)

    # Passing the reference compiles an untimed variant with all-world pose checks.
    (translation, angle), _, _ = checked(
        rollout(initial, inputs, reference.astype("f"))
    )
    steps = args.batch * len(reference)
    return {
        "workload": path.stem,
        "wall_seconds": times,
        "simulated_seconds_per_wall_second": steps
        * model.opt.timestep
        / float(np.median(times)),
        "peak_translation_difference_from_cpu_m": float(translation),
        "peak_angle_difference_from_cpu_rad": float(angle),
        "max_contacts_in_batch": peak_contacts,
        "max_constraints_per_world": peak_constraints,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("replays", nargs="+", type=Path)
    parser.add_argument("--batch", type=int, required=True)
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--contacts-per-world", type=int, default=128)
    parser.add_argument("--constraint-capacity", type=int, default=512)
    args = parser.parse_args()
    if (
        min(args.batch, args.repeats, args.contacts_per_world, args.constraint_capacity)
        <= 0
    ):
        parser.error("batch size, repeats and capacities must be positive")
    device = jax.devices()[0]
    accelerator = (device.client.platform_version + device.device_kind).lower()
    if device.platform != "gpu" or not any(
        tag in accelerator for tag in ("cuda", "nvidia")
    ):
        raise SystemExit("This benchmark needs an NVIDIA CUDA device")
    print(
        json.dumps(
            {
                "device": device.device_kind,
                "batch": args.batch,
                "versions": {
                    pkg: version(pkg) for pkg in ("mujoco-mjx", "jax", "warp-lang")
                },
                "results": [run(path, args) for path in args.replays],
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()

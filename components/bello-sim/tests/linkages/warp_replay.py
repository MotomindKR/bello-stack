# /// script
# dependencies = ["mujoco-mjx[warp]==3.12.0", "mujoco==3.12.0", "jax[cuda12]", "numpy"]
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

    def step(data, inputs):
        ctrl, wrench = inputs

        def one(world):
            return mjx.step(
                device_model,
                world.replace(
                    ctrl=ctrl, xfrc_applied=world.xfrc_applied.at[body].set(wrench)
                ),
            )

        data = jax.vmap(one)(data)
        # Warp has one contact buffer shared across the batch and per-world constraint buffers.
        return data, (data.qpos[0], data._impl.nacon.max(), data._impl.nefc.max())

    @jax.jit
    def rollout(initial, inputs):
        data, (qpos, contacts, constraints) = jax.lax.scan(step, initial, inputs)
        return qpos, contacts.max(), constraints.max(), jnp.all(jnp.isfinite(data.qpos))

    warm = jax.block_until_ready(rollout(initial, inputs))
    pos, contacts, constraints, finite = map(np.asarray, warm)
    if (
        not finite
        or not np.isfinite(pos).all()
        or contacts >= capacity
        or constraints >= args.constraint_capacity
    ):
        raise ValueError(
            f"invalid rollout or exhausted buffers: {contacts=}, {constraints=}"
        )
    if contacts == 0 or np.max(np.ptp(pos, axis=0)) < 1e-3:
        raise ValueError("replay produced no contacts or motion")
    times = []
    for _ in range(args.repeats):
        start = time.perf_counter()
        jax.block_until_ready(rollout(initial, inputs))
        times.append(time.perf_counter() - start)
    steps = args.batch * len(reference)
    return {
        "workload": path.stem,
        "wall_seconds": times,
        "simulated_seconds_per_wall_second": steps
        * model.opt.timestep
        / float(np.median(times)),
        "peak_qpos_difference_from_cpu": float(np.max(abs(pos - reference))),
        "max_contacts_in_batch": int(contacts),
        "max_constraints_per_world": int(constraints),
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

"""Sim-to-sim check of a Go2 policy trained on Vernon physics against MuJoCo, over rigid terrain.

python -m legged_lab.vernon.sim2sim --checkpoint logs/vernon/go2/<run>/model_2000.pt

Both simulators step Menagerie's Go2 at the environment's settings (`mujoco_go2.py`): its substep, gravity, gains,
effort limits and terrain, with no randomization, pushes or noise. MuJoCo runs twice, with the contacts the MJCF
authors (`mujoco`) and with contacts matched to Vernon's (`matched`). Per terrain and velocity command:

- closed loop, the policy walks each simulator from the same state, and the report compares what it achieves: the
  velocities it tracks, its height over the ground, its gait (`gait.py`: footfall rate, duty factor,
  swing clearance, diagonal synchrony, pitch), its mechanical power and whether it falls;
- open loop, MuJoCo replays the actions the policy took in Vernon from the same state, and the report gives how far
  the base drifts apart over time.

The report prints and is written as JSON beside the checkpoint.
"""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
import torch
from engine.application import Application, application
from rsl_rl.runners import OnPolicyRunner
from tensordict import TensorDict

from legged_lab.vernon.gait import gait_metrics, passive_power
from legged_lab.vernon.go2 import go2_cfg, go2_train_cfg
from legged_lab.vernon.mujoco_go2 import MujocoGo2, joint_losses
from legged_lab.vernon.terrain import TerrainCfg
from legged_lab.vernon.vec_env import (
    BASE_CONFIGS,
    BASE_DOFS,
    CONTACT_FORCE,
    RandomizationCfg,
    VernonVecEnv,
)

# Named for what the robot meets walking out from its tile's center: a pyramid's stairs lead down, a pit's up.
TERRAINS = {
    "flat": TerrainCfg(proportions=(("flat", 1.0),)),
    "slope": TerrainCfg(proportions=(("slope", 1.0),), slope=(0.25, 0.25)),
    "rough": TerrainCfg(proportions=(("rough", 1.0),), slope=(0.0, 0.0)),
    "stairs_down": TerrainCfg(
        proportions=(("stairs_up", 1.0),), step_height=(0.08, 0.08)
    ),
    "stairs_up": TerrainCfg(
        proportions=(("stairs_down", 1.0),), step_height=(0.08, 0.08)
    ),
}
COMMANDS = ((0.5, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.5, 0.0), (0.0, 0.0, 1.0))
SECONDS = 6.0
# The first second, while the robot gets going, is left out of the averages.
SETTLE = 1.0
REPLAY_TIMES = (0.25, 0.5, 1.0, 2.0)
TWINS = ("mujoco", "matched")
# Both simulators load the same MJCF, so its joint losses price both runs' joint speeds.
LOSSES = joint_losses()


@dataclass
class Trace:
    """Per environment step of one run: the base's state, its velocities along its own axes, its height over the
    ground, the feet touching it and how high their spheres clear the ground under them, the joints' mechanical
    power and what of it their losses take, and whether it has fallen."""

    q: list
    lin_vel: list
    ang_vel: list
    height: list
    feet: list
    clearance: list
    power: list
    passive: list
    fallen: list

    @classmethod
    def empty(cls) -> Trace:
        return cls([], [], [], [], [], [], [], [], [])

    def arrays(self) -> dict[str, np.ndarray]:
        return {name: np.asarray(values) for name, values in vars(self).items()}


def _rotate_inverse(quaternion: np.ndarray, vector: np.ndarray) -> np.ndarray:
    w, axis = quaternion[0], -quaternion[1:4]
    twice = 2.0 * np.cross(axis, vector)
    return vector + w * twice + np.cross(axis, twice)


def _yaw(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _metrics(trace: Trace, command, dt: float, mass: float) -> dict:
    """The run's fall, tracking and gait (`gait.gait_metrics`) over its steps after the first `SETTLE` seconds and
    before any fall; `mass` is the robot's."""
    t = trace.arrays()
    steps = len(t["fallen"])
    fallen = np.flatnonzero(t["fallen"])
    standing = steps if fallen.size == 0 else int(fallen[0])
    window = slice(
        int(round(SETTLE / dt)), max(standing, int(round(SETTLE / dt)) + 1)
    )
    velocity = np.concatenate(
        [t["lin_vel"][:, 0:2], t["ang_vel"][:, 2:3]], axis=1
    )[window]
    return {
        "fell_at_s": None if fallen.size == 0 else standing * dt,
        "velocity": velocity.mean(axis=0).round(4).tolist(),
        "tracking_rms": float(
            np.sqrt(((velocity - np.asarray(command)) ** 2).sum(axis=1).mean())
        ),
        **gait_metrics(
            t["feet"][window],
            t["clearance"][window],
            t["height"][window],
            t["q"][window],
            t["lin_vel"][window],
            t["power"][window],
            t["passive"][window],
            mass,
            dt,
        ),
    }


def load_policy(checkpoint: Path, env: VernonVecEnv):
    """The checkpoint's inference policy, on the CPU."""
    runner = OnPolicyRunner(env, go2_train_cfg(), log_dir=None, device="cpu")
    runner.load(str(checkpoint), map_location="cpu")
    return runner.get_inference_policy("cpu")


def _vernon(
    env: VernonVecEnv, policy, steps: int, commands=COMMANDS
) -> tuple[list[Trace], np.ndarray, np.ndarray, np.ndarray]:
    """Walks world k under `commands[k]`; returns the traces, the starting states and the actions taken."""
    n = env.num_envs
    env.reset()
    env.set_commands(torch.tensor(commands))
    q0, v0 = env.q.numpy().copy(), env.v.numpy().copy()
    traces = [Trace.empty() for _ in range(n)]
    actions = np.zeros((steps, n, env.num_actions))
    fallen = np.zeros(n, dtype=bool)
    with torch.no_grad():
        for step in range(steps):
            action = policy(env.get_observations())
            actions[step] = action.numpy()
            env.step(action)
            q = env.q.numpy()
            terrain = env.terrain
            ground = terrain.height_at(q[:, 4], q[:, 5])
            touching = (
                env.contact_forces[:, env.feet, 2].numpy() > CONTACT_FORCE
            )
            base = (
                (env.contact_forces[:, env.terminal_links].norm(dim=2) > 1.0)
                .any(dim=1)
                .numpy()
            )
            # A fallen robot restarts; its run ends where it fell.
            fallen |= base | (env.gravity_b[:, 2].numpy() > -0.3)
            power = (env.torques() * env.joint_v).abs().sum(dim=1).numpy()
            passive = passive_power(env.joint_v.numpy(), *LOSSES)
            clearance = env.clearance.numpy()
            for k, trace in enumerate(traces):
                trace.q.append(q[k].copy())
                trace.lin_vel.append(env.lin_vel_b[k].numpy().copy())
                trace.ang_vel.append(env.ang_vel_b[k].numpy().copy())
                trace.height.append(q[k, 6] - ground[k])
                trace.feet.append(touching[k])
                trace.clearance.append(clearance[k].copy())
                trace.power.append(power[k])
                trace.passive.append(passive[k])
                trace.fallen.append(bool(fallen[k]))
    return traces, q0, v0, actions


def _mujoco(
    twin: MujocoGo2,
    terrain,
    q0,
    v0,
    command,
    steps: int,
    policy=None,
    actions=None,
) -> Trace:
    """Walks the twin from (q0, v0) under the policy, or replays `actions`."""
    twin.set_state(q0, v0)
    trace = Trace.empty()
    fallen = False
    with torch.no_grad():
        for step in range(steps):
            if actions is None:
                observation = torch.tensor(
                    twin.observe(np.asarray(command)), dtype=torch.float32
                )
                action = policy(
                    TensorDict({"policy": observation[None]}, batch_size=[1])
                )[0].numpy()
            else:
                action = actions[step]
            twin.step(action)
            q, v = twin.state()
            gravity = _rotate_inverse(q[0:4], np.array([0.0, 0.0, -1.0]))
            fallen |= twin.base_touching() or gravity[2] > -0.3
            trace.q.append(q)
            trace.lin_vel.append(_rotate_inverse(q[0:4], v[3:6]))
            trace.ang_vel.append(_rotate_inverse(q[0:4], v[0:3]))
            trace.height.append(q[6] - float(terrain.height_at(q[4], q[5])))
            trace.feet.append(twin.feet_touching())
            trace.clearance.append(twin.foot_clearance(terrain))
            trace.power.append(
                float(np.abs(twin.torques() * v[BASE_DOFS:]).sum())
            )
            trace.passive.append(float(passive_power(v[BASE_DOFS:], *LOSSES)))
            trace.fallen.append(bool(fallen))
    return trace


def _replay_gaps(vernon: Trace, mujoco_trace: Trace, dt: float) -> dict:
    a, b = np.asarray(vernon.q), np.asarray(mujoco_trace.q)
    gaps = {}
    for seconds in REPLAY_TIMES:
        k = int(round(seconds / dt)) - 1
        if k < len(a):
            gaps[f"{seconds}s"] = {
                "position_m": float(np.linalg.norm(a[k, 4:7] - b[k, 4:7])),
                "yaw_rad": float(
                    abs(np.angle(np.exp(1j * (_yaw(a[k]) - _yaw(b[k])))))
                ),
                "joint_rms_rad": float(
                    np.sqrt(
                        (
                            (a[k, BASE_CONFIGS:] - b[k, BASE_CONFIGS:]) ** 2
                        ).mean()
                    )
                ),
            }
    return gaps


def evaluate(
    app: Application,
    checkpoint: Path,
    terrains=TERRAINS,
    seconds: float = SECONDS,
    commands=COMMANDS,
    twins=TWINS,
    replay: bool = True,
) -> dict:
    """Per terrain and command the policy's runs in Vernon, on `app`'s CPU, and each of `twins`, closed loop, and with
    `replay` the twins replaying Vernon's actions open loop."""
    report = {
        "checkpoint": str(checkpoint),
        "seconds": seconds,
        "commands": [list(command) for command in commands],
        "terrains": {},
    }
    policy = None
    for name, terrain_cfg in terrains.items():
        cfg = go2_cfg(
            len(commands),
            terrain=replace(terrain_cfg, levels=1, columns=1, start_levels=1),
            randomization=RandomizationCfg(friction=None, added_base_mass=None),
            sensors=None,
            spawn_spread=0.0,
            spawn_yaw=0.0,
            episode_seconds=1e6,
            command_seconds=1e6,
        )
        env = VernonVecEnv(cfg, app)
        if policy is None:
            policy = load_policy(checkpoint, env)
        steps = int(round(seconds / cfg.dt))
        traces, q0, v0, actions = _vernon(env, policy, steps, commands)
        mass = float(env.masses()[0])
        runs = {
            str(command): {"vernon": _metrics(traces[k], command, cfg.dt, mass)}
            for k, command in enumerate(commands)
        }
        for sim in twins:
            twin = MujocoGo2(
                cfg,
                env.terrain,
                friction=cfg.terrain.friction,
                matched_contacts=sim == "matched",
            )
            for k, command in enumerate(commands):
                walked = _mujoco(
                    twin,
                    env.terrain,
                    q0[k],
                    v0[k],
                    command,
                    steps,
                    policy=policy,
                )
                runs[str(command)][sim] = _metrics(
                    walked, command, cfg.dt, mass
                )
                if not replay:
                    continue
                replayed = _mujoco(
                    twin,
                    env.terrain,
                    q0[k],
                    v0[k],
                    command,
                    steps,
                    actions=actions[:, k],
                )
                runs[str(command)][f"{sim}_open_loop"] = _replay_gaps(
                    traces[k], replayed, cfg.dt
                )
        report["terrains"][name] = runs
        del env
    return report


# The gate, per terrain and command, asks two things apart. The policy's: on Vernon no fall over the run, the tracked
# velocity within `GATE_VELOCITY` of the command on each axis, and the RMS tracking error under `GATE_TRACKING`. The
# transfer's, on each twin: no fall where Vernon stands, the tracked velocity within `GATE_TRANSFER_VELOCITY` of
# Vernon's on each axis, and the RMS tracking error at most `GATE_TRANSFER_TRACKING` over Vernon's; open loop on flat
# ground the twins' bases within `GATE_REPLAY` of Vernon's a quarter second in. A policy that tracks poorly in both
# fails the first, not the second.
GATE_VELOCITY = 0.25
GATE_TRACKING = 0.35
GATE_TRANSFER_VELOCITY = 0.15
GATE_TRANSFER_TRACKING = 0.1
GATE_REPLAY = 0.02


def gate(report: dict) -> list[str]:
    """The gate's failures in `report`, each tagged `policy` or `transfer`; empty when the policy tracks its commands
    on Vernon and transfers."""
    failures = []
    commands = {
        str(tuple(command)): command
        for command in report.get("commands", COMMANDS)
    }
    for terrain, runs in report["terrains"].items():
        for command, run in runs.items():
            target = np.asarray(commands[command])
            trained = run["vernon"]
            where = f"policy: {terrain} {command} vernon"
            if trained["fell_at_s"] is not None:
                failures.append(
                    f"{where}: fell at {trained['fell_at_s']:.1f} s"
                )
            off = np.abs(np.asarray(trained["velocity"]) - target).max()
            if off > GATE_VELOCITY:
                failures.append(
                    f"{where}: velocity {trained['velocity']} is {off:.2f} off the command"
                )
            if trained["tracking_rms"] > GATE_TRACKING:
                failures.append(
                    f"{where}: tracking RMS {trained['tracking_rms']:.2f}"
                )
            for sim in TWINS:
                m = run[sim]
                where = f"transfer: {terrain} {command} {sim}"
                if m["fell_at_s"] is not None and trained["fell_at_s"] is None:
                    failures.append(f"{where}: fell at {m['fell_at_s']:.1f} s")
                off = np.abs(
                    np.asarray(m["velocity"]) - np.asarray(trained["velocity"])
                ).max()
                if off > GATE_TRANSFER_VELOCITY:
                    failures.append(
                        f"{where}: velocity {m['velocity']} is {off:.2f} off Vernon's"
                    )
                if (
                    m["tracking_rms"]
                    > trained["tracking_rms"] + GATE_TRANSFER_TRACKING
                ):
                    failures.append(
                        f"{where}: tracking RMS {m['tracking_rms']:.2f} against Vernon's {trained['tracking_rms']:.2f}"
                    )
                replay = run[f"{sim}_open_loop"].get(f"{REPLAY_TIMES[0]}s")
                if (
                    terrain == "flat"
                    and replay
                    and replay["position_m"] > GATE_REPLAY
                ):
                    failures.append(
                        f"{where}: open loop {replay['position_m'] * 100:.1f} cm apart at {REPLAY_TIMES[0]} s"
                    )
    return failures


def _print(report: dict) -> None:
    header = f"{'terrain':<12}{'command':<18}{'sim':<8}{'fell':>6}{'vx':>7}{'vy':>7}{'wz':>7}{'rms':>7}{'h':>7}{'duty':>6}{'steps/s':>8}{'clear':>7}{'W':>7}"
    print(header)
    for terrain, runs in report["terrains"].items():
        for command, run in runs.items():
            for sim in ("vernon", *TWINS):
                m = run[sim]
                fell = (
                    "-" if m["fell_at_s"] is None else f"{m['fell_at_s']:.1f}"
                )
                vx, vy, wz = m["velocity"]
                print(
                    f"{terrain:<12}{command:<18}{sim:<8}{fell:>6}{vx:>7.2f}{vy:>7.2f}{wz:>7.2f}{m['tracking_rms']:>7.2f}"
                    f"{m['height_m']:>7.3f}{m['duty_factor']:>6.2f}{m['footfalls_per_s']:>8.2f}{m['clearance_m']:>7.3f}{m['power_w']:>7.1f}"
                )
            for sim in TWINS:
                gaps = ", ".join(
                    f"{t}: {g['position_m']:.3f} m / {g['yaw_rad']:.3f} rad / {g['joint_rms_rad']:.3f} rad"
                    for t, g in run[f"{sim}_open_loop"].items()
                )
                print(f"{'':<22}{sim:<8}open loop {gaps}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=SECONDS)
    arguments = parser.parse_args()
    with application("cpu") as app:
        report = evaluate(app, arguments.checkpoint, seconds=arguments.seconds)
    _print(report)
    out = arguments.checkpoint.with_name(
        arguments.checkpoint.stem + "_sim2sim.json"
    )
    report["gate"] = gate(report)
    out.write_text(json.dumps(report, indent=2))
    print(f"report in {out}")
    for failure in report["gate"]:
        print(f"GATE FAIL {failure}")
    print("gate", "failed" if report["gate"] else "passed")
    raise SystemExit(1 if report["gate"] else 0)


if __name__ == "__main__":
    main()

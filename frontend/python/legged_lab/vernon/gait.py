"""Gait metrics of a Go2 policy against a trot's target ranges, in Vernon and its MuJoCo twin.

python -m legged_lab.vernon.gait --checkpoint logs/vernon/go2/<run>/model_1999.pt

A Go2 trots at 2 to 2.5 Hz with a duty factor near 0.5, its diagonal feet in step, swinging its feet about 8 cm
clear of the ground, its base level and near its standing height. Per terrain and walking command the probe runs
the policy closed loop as `sim2sim.py` does and reports:

- `footfalls_per_s`: each foot's touchdowns per second, the gait's frequency;
- `duty_factor`: the share of time a foot is on the ground;
- `clearance_m`: the highest a foot's sphere clears the ground under it in a swing, over the completed swings;
- `diagonal_sync`: the share of time each diagonal's feet are on or off the ground together;
- `height_m`, `pitch_rad`, `pitch_std_rad`: the base's height over the ground under it, and its pitch (positive nose
  down) and pitch's spread;
- `power_w` and `cost_of_transport`: the joints' mechanical power, and that over the weight times the speed;
- `passive_w`: of that power, what the joints' damping and friction loss in the MJCF take at the joints' speeds.

The report prints with each metric outside its `TARGETS` range marked, and is written as JSON beside the
checkpoint. The probe exits 1 when a metric misses its range in Vernon.

Power has no target. Menagerie's Go2 damps every joint by 2 N m s/rad, and at a 2 Hz trot's joint speeds that takes
150 W at 0.5 m/s, a cost of transport of 2 before the gait does any work. A real Go2's cost of transport, near 1,
bounds a robot with lossless joints, not this model.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from engine.physics.template import GRAVITY

# The feet in the MJCF's order, FL, FR, RL, RR, which both simulators keep; a trot's diagonals.
DIAGONALS = ((0, 3), (1, 2))
TARGETS = {
    "footfalls_per_s": (2.0, 2.5),
    "duty_factor": (0.4, 0.6),
    "clearance_m": (0.05, 0.12),
    "diagonal_sync": (0.8, 1.0),
    "height_m": (0.26, 0.34),
    "pitch_rad": (-0.1, 0.1),
    "pitch_std_rad": (0.0, 0.05),
}
REPORTED = ("power_w", "passive_w", "cost_of_transport")
# Walking commands, the ones a trot's targets apply to.
COMMANDS = ((0.5, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.5, 0.0))
GAIT_TERRAINS = ("flat", "rough")


def pitch(q: np.ndarray) -> np.ndarray:
    """The base's pitch (rad) of configurations `q` (w, x, y, z first), positive nose down."""
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0))


def swing_apexes(feet: np.ndarray, clearance: np.ndarray) -> np.ndarray:
    """The highest clearance of every completed swing, from a foot's liftoff to its touchdown, over all feet."""
    apexes = []
    for f in range(feet.shape[1]):
        lifts = np.flatnonzero(feet[:-1, f] & ~feet[1:, f]) + 1
        lands = np.flatnonzero(~feet[:-1, f] & feet[1:, f]) + 1
        for start in lifts:
            later = lands[lands > start]
            if later.size:
                apexes.append(clearance[start : later[0], f].max())
    return np.asarray(apexes)


def gait_metrics(
    feet: np.ndarray,
    clearance: np.ndarray,
    height: np.ndarray,
    q: np.ndarray,
    lin_vel: np.ndarray,
    power: np.ndarray,
    passive: np.ndarray,
    mass: float,
    dt: float,
) -> dict:
    """The metrics over a run's steps: per step the feet touching (steps, feet), their clearance, the base's
    height, configuration and linear velocity along its axes, the joints' power and the share of it their losses
    take (`passive_power`); `mass` is the robot's."""
    feet = np.asarray(feet, dtype=bool)
    touchdowns = (feet[1:] & ~feet[:-1]).sum(axis=0)
    seconds = max(len(feet) - 1, 1) * dt
    apexes = swing_apexes(feet, np.asarray(clearance))
    sync = np.ones(len(feet), dtype=bool)
    for a, b in DIAGONALS:
        sync &= feet[:, a] == feet[:, b]
    pitches = pitch(np.asarray(q))
    speed = float(np.linalg.norm(np.asarray(lin_vel)[:, 0:2], axis=1).mean())
    mean_power = float(np.mean(power))
    return {
        "footfalls_per_s": float(touchdowns.mean() / seconds),
        "duty_factor": float(feet.mean()),
        "clearance_m": float(apexes.mean()) if apexes.size else 0.0,
        "diagonal_sync": float(sync.mean()),
        "height_m": float(np.mean(height)),
        "pitch_rad": float(pitches.mean()),
        "pitch_std_rad": float(pitches.std()),
        "power_w": mean_power,
        "passive_w": float(np.mean(passive)),
        "cost_of_transport": mean_power / (mass * GRAVITY * max(speed, 1e-3)),
    }


def passive_power(
    joint_v: np.ndarray, damping: np.ndarray, frictionloss: np.ndarray
) -> np.ndarray:
    """The power (W) joints moving at `joint_v` (..., joints) lose to their damping and friction loss."""
    return (damping * joint_v**2 + frictionloss * np.abs(joint_v)).sum(axis=-1)


def misses(metrics: dict) -> list[str]:
    """The metrics outside their target ranges."""
    return [
        name
        for name, (low, high) in TARGETS.items()
        if not low <= metrics[name] <= high
    ]


def probe(
    checkpoint: Path, terrains=GAIT_TERRAINS, seconds: float = 6.0
) -> dict:
    # sim2sim reads the gait metrics into its report, so it is imported here rather than at the top.
    from legged_lab.vernon import sim2sim

    selected = {name: sim2sim.TERRAINS[name] for name in terrains}
    report = sim2sim.evaluate(
        checkpoint,
        terrains=selected,
        seconds=seconds,
        commands=COMMANDS,
        twins=("mujoco",),
        replay=False,
    )
    report["targets"] = TARGETS
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--terrains", nargs="+", default=list(GAIT_TERRAINS))
    parser.add_argument("--seconds", type=float, default=6.0)
    arguments = parser.parse_args()
    report = probe(arguments.checkpoint, arguments.terrains, arguments.seconds)
    names = list(TARGETS) + list(REPORTED)
    print(
        f"{'terrain':<8}{'command':<18}{'sim':<8}"
        + "".join(f"{n[:12]:>14}" for n in names)
    )
    print(
        f"{'':<34}"
        + "".join(f"{f'{lo:g}-{hi:g}':>14}" for lo, hi in TARGETS.values())
    )
    failed = []
    for terrain, runs in report["terrains"].items():
        for command, run in runs.items():
            for sim in ("vernon", "mujoco"):
                m = run[sim]
                missed = misses(m)
                if sim == "vernon":
                    failed += [
                        f"{terrain} {command} {name} {m[name]:.3f}"
                        for name in missed
                    ]
                cells = "".join(
                    f"{('*' if n in missed else '') + f'{m[n]:.3f}':>14}"
                    for n in names
                )
                print(f"{terrain:<8}{command:<18}{sim:<8}{cells}")
    out = arguments.checkpoint.with_name(
        arguments.checkpoint.stem + "_gait.json"
    )
    report["misses"] = failed
    out.write_text(json.dumps(report, indent=2))
    print(f"report in {out}")
    for miss in failed:
        print(f"GAIT MISS {miss}")
    raise SystemExit(1 if failed else 0)


if __name__ == "__main__":
    main()

"""The determinism gate: the batch step a policy trains and plays on repeats itself bit for bit from the same state and
actions, on the CPU and on CUDA, and CUDA's f32 step follows the CPU's f64 one while the robot walks open loop."""

import numpy as np
import pytest
import torch
from legged_lab.vernon.go2 import go2_cfg
from legged_lab.vernon.terrain import TerrainCfg
from legged_lab.vernon.vec_env import (
    BASE_CONFIGS,
    BASE_DOFS,
    RandomizationCfg,
    VernonVecEnv,
)

STEPS = 50


def _cfg(randomized: bool):
    randomization = (
        RandomizationCfg(friction=(0.5, 1.25), added_base_mass=(-1.0, 3.0))
        if randomized
        else RandomizationCfg(friction=None, added_base_mass=None)
    )
    return go2_cfg(
        4,
        terrain=TerrainCfg(
            levels=1, columns=2, start_levels=1, proportions=(("rough", 1.0),)
        ),
        randomization=randomization,
        sensors=None,
        spawn_spread=0.0,
        spawn_yaw=0.0,
        episode_seconds=1e6,
        command_seconds=1e6,
    )


def _actions(num_actions: int) -> torch.Tensor:
    """A trot-like open-loop swing per world, the same for every run."""
    t = torch.arange(STEPS)[:, None, None] * 0.02
    phase = torch.linspace(0.0, 2.0 * np.pi, 4 * num_actions).reshape(
        1, 4, num_actions
    )
    return 0.6 * torch.sin(2.0 * np.pi * 2.0 * t + phase)


def _run(device: str, randomized: bool = True) -> np.ndarray:
    env = VernonVecEnv(_cfg(randomized), device=device)
    # Each device's generator draws its own stream; the robots start from the stance without the reset's jitter.
    env.q[:, BASE_CONFIGS:] = env.stance
    env.command_storage[:, BASE_DOFS:] = env.stance
    env.previous_storage.copy_(env.command_storage)
    actions = _actions(env.num_actions).to(device)
    trajectory = []
    for step in range(STEPS):
        env.step(actions[step])
        trajectory.append(env.q.double().cpu().numpy().copy())
    del env
    return np.stack(trajectory)


def test_the_cpu_step_repeats_itself_bit_for_bit():
    first, second = _run("cpu"), _run("cpu")
    assert np.isfinite(first).all()
    assert np.array_equal(first, second)


cuda = pytest.mark.skipif(
    not torch.cuda.is_available(), reason="no CUDA device"
)


@cuda
def test_the_cuda_step_repeats_itself_bit_for_bit():
    first, second = _run("cuda"), _run("cuda")
    assert np.isfinite(first).all()
    assert np.array_equal(first, second)


@cuda
def test_the_cuda_step_follows_the_cpus_while_the_robot_walks():
    """f32 against f64 over a second of contacts on rough ground: the bases stay within a centimeter and the joints
    within hundredths of a radian, as two roundings of one contact model part slowly."""
    cpu, gpu = _run("cpu", randomized=False), _run("cuda", randomized=False)
    base = np.linalg.norm(cpu[:, :, 4:7] - gpu[:, :, 4:7], axis=2)
    joints = np.sqrt(
        ((cpu[:, :, BASE_CONFIGS:] - gpu[:, :, BASE_CONFIGS:]) ** 2).mean(
            axis=2
        )
    )
    assert base[: STEPS // 2].max() < 2e-3
    assert base.max() < 1e-2
    assert joints.max() < 0.03

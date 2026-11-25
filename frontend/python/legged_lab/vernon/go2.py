"""Unitree Go2 (Menagerie's MJCF) walking over a curriculum of terrain, with legged_gym's rough-terrain task: its
Go2 stance, its rewards, domain randomization and observation noise, the base's linear velocity observed as a state
estimator gives it, and the height scan in the privileged critic only, so the policy walks blind as a Go2 without a
height map deploys."""

from __future__ import annotations

import math

from legged_lab.vernon.terrain import TerrainCfg
from legged_lab.vernon.vec_env import (
    SCENES,
    LocomotionCfg,
    NoiseCfg,
    RandomizationCfg,
    RewardScales,
    ScanCfg,
)


def go2_cfg(num_envs: int = 4096, **overrides) -> LocomotionCfg:
    settings = dict(
        scene=SCENES / "go2.scene.json",
        stance={
            "L_hip_joint": 0.1,
            "R_hip_joint": -0.1,
            "FL_thigh_joint": 0.8,
            "FR_thigh_joint": 0.8,
            "RL_thigh_joint": 1.0,
            "RR_thigh_joint": 1.0,
            "calf_joint": -1.5,
        },
        # The stance's legs reach 0.333 m below the base unloaded; it settles to 0.27 m under its weight.
        base_height=0.34,
        num_envs=num_envs,
        dt=0.02,
        substeps=4,
        # MuJoCo Playground's servo for this model: its joints' damping of 2 N m s/rad slows a 20 N m/rad servo to a
        # 0.125 s lag, too slow to trot.
        kp=35.0,
        kv=0.5,
        action_scale=0.5,
        lin_vel_x=(-1.0, 1.0),
        lin_vel_y=(-1.0, 1.0),
        ang_vel_z=(-1.0, 1.0),
        observe_lin_vel=True,
        terminate_on=("base",),
        penalize_on=("hip", "thigh"),
        feet=("calf",),
        only_positive_rewards=True,
        rewards=RewardScales(
            orientation=0.0,
            termination=0.0,
            feet_air_time=1.0,
            torques=-1e-5,
            joint_limits=-10.0,
        ),
        randomization=RandomizationCfg(
            friction=(0.5, 1.25),
            added_base_mass=(-1.0, 3.0),
            gain_scale=(0.9, 1.1),
            # From MuJoCo's Menagerie feet, which its foot `solimp` sinks 13 mm standing (between 3 and 5 kN/m here),
            # to near-rigid: a policy that knew one contact froze in a crouch under the other.
            foot_stiffness=(3e3, 1e6),
            push_seconds=15.0,
            push_speed=1.0,
        ),
        noise=NoiseCfg(),
        terrain=TerrainCfg(),
        scan=ScanCfg(link="base"),
        spawn_spread=1.0,
        spawn_yaw=math.pi,
        # A fallen base lying across 0.1 m terrain cells overlaps tens of triangles.
        pairs_per_shape=16,
    )
    settings.update(overrides)
    return LocomotionCfg(**settings)


def go2_train_cfg(experiment: str = "go2_rough") -> dict:
    """rsl_rl's PPO with legged_gym's rough-terrain settings."""
    return {
        "num_steps_per_env": 24,
        "save_interval": 100,
        "experiment_name": experiment,
        "run_name": "",
        "logger": "tensorboard",
        "obs_groups": {"actor": ["policy"], "critic": ["critic"]},
        "algorithm": {
            "class_name": "PPO",
            "num_learning_epochs": 5,
            "num_mini_batches": 4,
            "clip_param": 0.2,
            "gamma": 0.99,
            "lam": 0.95,
            "value_loss_coef": 1.0,
            "entropy_coef": 0.01,
            "learning_rate": 1e-3,
            "max_grad_norm": 1.0,
            "schedule": "adaptive",
            "desired_kl": 0.01,
            "rnd_cfg": None,
            "symmetry_cfg": None,
        },
        "actor": {
            "class_name": "MLPModel",
            "hidden_dims": [512, 256, 128],
            "activation": "elu",
            "obs_normalization": False,
            "distribution_cfg": {
                "class_name": "GaussianDistribution",
                "init_std": 1.0,
            },
        },
        "critic": {
            "class_name": "MLPModel",
            "hidden_dims": [512, 256, 128],
            "activation": "elu",
            "obs_normalization": False,
        },
    }

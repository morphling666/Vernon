"""LittleDog walking on flat ground, cooked from its robot manifest."""

from __future__ import annotations

from engine.physics.cook import add_robot
from engine.physics.programs import LITTLEDOG
from engine.physics.template import TemplateBuilder, WorldTemplate

from legged_lab.vernon.vec_env import LocomotionCfg


def littledog_template() -> WorldTemplate:
    builder = TemplateBuilder()
    add_robot(builder, LITTLEDOG, position=(0.0, 0.0, 0.2))
    return builder.build()


def littledog_cfg(num_envs: int = 4096, **overrides) -> LocomotionCfg:
    return LocomotionCfg(
        template=littledog_template,
        stance={"hip_pitch": 0.6, "knee": -1.2},
        base_height=0.18,
        num_envs=num_envs,
        **overrides,
    )


def littledog_train_cfg(experiment: str = "littledog_flat") -> dict:
    """rsl_rl's PPO with legged_gym's flat-terrain settings."""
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
            "hidden_dims": [256, 128, 64],
            "activation": "elu",
            "obs_normalization": False,
            "distribution_cfg": {
                "class_name": "GaussianDistribution",
                "init_std": 1.0,
            },
        },
        "critic": {
            "class_name": "MLPModel",
            "hidden_dims": [256, 128, 64],
            "activation": "elu",
            "obs_normalization": False,
        },
    }

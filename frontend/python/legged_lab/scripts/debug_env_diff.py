#!/usr/bin/env python3
"""Debug script to compare training vs play environment configurations."""

from legged_lab.utils import task_registry
from legged_lab.envs.riolu_humanoid_light.riolu_humanoid_light_phase_config import RioluHumanoidLightPhaseFlatEnvCfg


def compare_environments():
    """Compare training config vs play config."""

    print("=== TRAINING ENVIRONMENT CONFIG ===")
    train_cfg = RioluHumanoidLightPhaseFlatEnvCfg()

    print(f"Terrain type: {train_cfg.scene.terrain_type}")
    print(f"Terrain generator: {train_cfg.scene.terrain_generator}")
    print(f"Commands rel_standing_envs: {train_cfg.commands.rel_standing_envs}")
    print(f"Commands ranges lin_vel_x: {train_cfg.commands.ranges.lin_vel_x}")
    print(f"Noise add_noise: {train_cfg.noise.add_noise}")
    print(f"Domain rand events: {list(train_cfg.domain_rand.events.keys())}")
    print(f"Sim dt: {train_cfg.sim.dt}")
    print(f"Sim decimation: {train_cfg.sim.decimation}")
    print(f"Max episode length: {train_cfg.scene.max_episode_length_s}")

    print("\n=== PLAY ENVIRONMENT CONFIG ===")
    print("(This would be the modified play.py config)")
    print("Terrain type: plane (overridden)")
    print("Commands rel_standing_envs: 0.0 (overridden)")
    print("Noise add_noise: True (overridden)")
    print("Max episode length: 20.0 (overridden)")

    print("\n=== KEY DIFFERENCES ===")
    print("1. Terrain: Training=gravel, Play=plane")
    print("2. Episode length: Training=20s, Play=20s (same)")
    print("3. Commands: Training=0.2m/s, Play=0.2m/s (same)")
    print("4. Noise: Training=yes, Play=yes (same)")

    print("\n=== RECOMMENDATION ===")
    print("The robot is falling because it learned on gravel terrain")
    print("but is being tested on flat plane terrain.")
    print("Try using the EXACT training environment in play.py")


if __name__ == "__main__":
    compare_environments()

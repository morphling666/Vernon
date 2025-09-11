import os
import torch
from legged_lab.utils import task_registry

import argparse

from isaaclab.app import AppLauncher
from rsl_rl.runners import OnPolicyRunner
# local imports
import legged_lab.utils.cli_args as cli_args  # isort: skip

# add argparse arguments
parser = argparse.ArgumentParser(description="Train an RL agent with RSL-RL.")
parser.add_argument("--task", type=str, default=None, help="Name of the task.")
parser.add_argument("--num_envs",
                    type=int,
                    default=None,
                    help="Number of environments to simulate.")
parser.add_argument("--seed",
                    type=int,
                    default=None,
                    help="Seed used for the environment")

# append RSL-RL cli arguments
cli_args.add_rsl_rl_args(parser)
# append AppLauncher cli args
AppLauncher.add_app_launcher_args(parser)
args_cli, hydra_args = parser.parse_known_args()

# launch omniverse app
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

from isaaclab_rl.rsl_rl import export_policy_as_jit, export_policy_as_onnx

from legged_lab.envs import *  # noqa:F401, F403
from legged_lab.utils.cli_args import update_rsl_rl_cfg
from isaaclab_tasks.utils import get_checkpoint_path


def play():
    runner: OnPolicyRunner
    env_cfg: BaseEnvCfg  # noqa:F405

    env_class_name = args_cli.task
    env_cfg, agent_cfg = task_registry.get_cfgs(env_class_name)

    # MINIMAL overrides for play mode - only change what's different from training
    env_cfg.scene.num_envs = 1  # Single environment for play

    # Force robot to spawn at origin for easier observation
    env_cfg.scene.env_spacing = 0.0  # No spacing between environments
    env_cfg.domain_rand.events.reset_base.params["pose_range"]["x"] = (0.0, 0.0)
    env_cfg.domain_rand.events.reset_base.params["pose_range"]["y"] = (0.0, 0.0)

    # Use single terrain patch centered at origin
    if env_cfg.scene.terrain_generator is not None:
        env_cfg.scene.terrain_generator.num_rows = 1
        env_cfg.scene.terrain_generator.num_cols = 1
        #env_cfg.scene.terrain_generator.curriculum = False
        #env_cfg.scene.terrain_generator.difficulty_range = (0.4, 0.4)
        #env_cfg.scene.terrain_generator.center_curriculum = True
        #env_cfg.scene.terrain_generator.center_curriculum_range = (0.0, 0.0)

    if args_cli.num_envs is not None:
        env_cfg.scene.num_envs = args_cli.num_envs

    agent_cfg = update_rsl_rl_cfg(agent_cfg, args_cli)
    env_cfg.scene.seed = agent_cfg.seed

    # Debug: Print default checkpoint values
    print(f"[INFO] Default load_run: {agent_cfg.load_run}")
    print(f"[INFO] Default load_checkpoint: {agent_cfg.load_checkpoint}")

    env_class = task_registry.get_task_class(env_class_name)
    env = env_class(env_cfg, args_cli.headless)

    log_root_path = os.path.join("logs", agent_cfg.experiment_name)
    log_root_path = os.path.abspath(log_root_path)
    print(f"[INFO] Loading experiment from directory: {log_root_path}")
    resume_path = get_checkpoint_path(log_root_path, agent_cfg.load_run,
                                      agent_cfg.load_checkpoint)
    log_dir = os.path.dirname(resume_path)

    # Debug: Print checkpoint information
    print(f"[INFO] Loading checkpoint: {resume_path}")
    print(f"[INFO] Load run: {agent_cfg.load_run}")
    print(f"[INFO] Load checkpoint: {agent_cfg.load_checkpoint}")

    # List available checkpoints
    if os.path.exists(log_root_path):
        print(f"[INFO] Available runs in {log_root_path}:")
        for run_dir in os.listdir(log_root_path):
            if os.path.isdir(os.path.join(log_root_path, run_dir)):
                print(f"  - {run_dir}")
                run_path = os.path.join(log_root_path, run_dir)
                checkpoint_files = [
                    f for f in os.listdir(run_path) if f.endswith('.pt')
                ]
                if checkpoint_files:
                    print(f"    Checkpoints: {checkpoint_files}")

    runner = OnPolicyRunner(env,
                            agent_cfg.to_dict(),
                            log_dir=log_dir,
                            device=agent_cfg.device)
    runner.load(resume_path, load_optimizer=False)

    policy = runner.get_inference_policy(device=env.device)

    if not args_cli.headless:
        from legged_lab.utils.keyboard import Keyboard
        keyboard = Keyboard(env)  # noqa:F841

    obs, _ = env.get_observations()

    # Force initial reset to standing pose
    env.reset(env_ids=torch.arange(env.num_envs, device=env.device))
    obs, _ = env.get_observations()

    # Record initial position for movement tracking
    initial_pos = env.scene["robot"].data.root_pos_w[0].clone()

    step_count = 0
    while simulation_app.is_running():
        step_count += 1

        # Debug: Print commands every 100 steps
        if step_count % 100 == 0 or step_count < 10:  # Also print first 10 steps
            cmd = env.command_generator.command
            print(
                f"Step {step_count}: Command vel_x={cmd[0,0]:.3f}, vel_y={cmd[0,1]:.3f}, ang_vel_z={cmd[0,2]:.3f}"
            )
            root_vel = env.scene["robot"].data.root_lin_vel_w[0]
            root_quat = env.scene["robot"].data.root_quat_w[0]
            root_pos = env.scene["robot"].data.root_pos_w[0]
            print(f"  Actual vel_x={root_vel[0]:.3f}, vel_y={root_vel[1]:.3f}")
            print(
                f"  Robot pos: x={root_pos[0]:.3f}, y={root_pos[1]:.3f}, z={root_pos[2]:.3f}"
            )
            print(
                f"  Robot quat: w={root_quat[0]:.3f}, x={root_quat[1]:.3f}, y={root_quat[2]:.3f}, z={root_quat[3]:.3f}"
            )

            # Check if robot is actually moving
            if step_count > 0:
                distance_moved = ((root_pos[0] - initial_pos[0])**2 +
                                  (root_pos[1] - initial_pos[1])**2)**0.5
                print(f"  Distance moved: {distance_moved:.3f}m")
                if distance_moved < 0.1:
                    print(
                        f"  WARNING: Robot barely moving! Distance: {distance_moved:.3f}m"
                    )

                # Debug velocity tracking reward (simplified)
                print(f"  Command: {cmd[:2]}")
                print(f"  Actual vel: {root_vel[:2]}")
                print(f"  Robot height: {root_pos[2]:.3f}")
                print(
                    f"  Robot orientation: w={root_quat[0]:.3f}, z={root_quat[3]:.3f}"
                )

                # Check if robot is tilted (roll/pitch)
                roll_pitch_magnitude = torch.sqrt(root_quat[1]**2 +
                                                  root_quat[2]**2)
                print(f"  Roll/pitch magnitude: {roll_pitch_magnitude:.3f}")
                if roll_pitch_magnitude > 0.1:
                    print(
                        f"  WARNING: Robot is tilted! This affects yaw frame reward."
                    )

        with torch.inference_mode():
            actions = policy(obs)
            obs, _, _, _ = env.step(actions)


if __name__ == '__main__':
    play()
    simulation_app.close()

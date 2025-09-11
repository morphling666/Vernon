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

    # Disable gravity for the robot
    #if hasattr(env_cfg.scene, 'robot') and hasattr(env_cfg.scene.robot, 'spawn') and hasattr(env_cfg.scene.robot.spawn, 'rigid_props'):
    #    env_cfg.scene.robot.spawn.rigid_props.disable_gravity = True

    env_cfg.noise.add_noise = False
    env_cfg.domain_rand.events.push_robot = None
    env_cfg.scene.max_episode_length_s = 40.
    env_cfg.scene.num_envs = 1
    env_cfg.scene.env_spacing = 2.5
    env_cfg.commands.ranges.lin_vel_x = (0.0, 0.0)
    env_cfg.commands.ranges.lin_vel_y = (0.0, 0.0)
    env_cfg.commands.ranges.heading = (0.0, 0.0)
    env_cfg.scene.height_scanner.drift_range = (0.0, 0.0)

    env_cfg.scene.terrain_generator = None
    env_cfg.scene.terrain_type = "plane"

    if env_cfg.scene.terrain_generator is not None:
        env_cfg.scene.terrain_generator.num_rows = 1
        env_cfg.scene.terrain_generator.num_cols = 1
        env_cfg.scene.terrain_generator.curriculum = False
        env_cfg.scene.terrain_generator.difficulty_range = (0.1, 0.1)

    if args_cli.num_envs is not None:
        env_cfg.scene.num_envs = args_cli.num_envs

    agent_cfg = update_rsl_rl_cfg(agent_cfg, args_cli)
    env_cfg.scene.seed = agent_cfg.seed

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

    runner = OnPolicyRunner(env,
                            agent_cfg.to_dict(),
                            log_dir=log_dir,
                            device=agent_cfg.device)
    runner.load(resume_path, load_optimizer=False)

    policy = runner.get_inference_policy(device=env.device)

    export_model_dir = os.path.join(os.path.dirname(resume_path), "exported")
    export_policy_as_jit(runner.alg.policy,
                         runner.obs_normalizer,
                         path=export_model_dir,
                         filename="policy.pt")
    export_policy_as_onnx(runner.alg.policy,
                          normalizer=runner.obs_normalizer,
                          path=export_model_dir,
                          filename="policy.onnx")

    if not args_cli.headless:
        from legged_lab.utils.keyboard import Keyboard
        keyboard = Keyboard(env)  # noqa:F841

    obs, _ = env.get_observations()

    step_count = 0
    all_obs_data = []  # List to accumulate all obs_to_save data
    all_actions_data = []  # List to accumulate all actions data
    last_reset_buf = torch.zeros(1, dtype=torch.bool,
                                 device=env.device)  # Track reset state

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

            # === HIP JOINT COLLISION DETECTION ===
            robot = env.scene["robot"]
            contact_sensor = env.scene.sensors["contact_sensor"]

            # Find hip joints
            hip_roll_1_idx = None
            hip_pitch_1_idx = None

            for i, name in enumerate(robot.data.body_names):
                if "hip_roll_1" in name.lower():
                    hip_roll_1_idx = i
                elif "hip_pitch_1" in name.lower():
                    hip_pitch_1_idx = i

            if hip_roll_1_idx is not None and hip_pitch_1_idx is not None:
                # Check collision and distance
                hip_roll_1_force = torch.norm(
                    contact_sensor.data.net_forces_w[0, hip_roll_1_idx, :])
                hip_pitch_1_force = torch.norm(
                    contact_sensor.data.net_forces_w[0, hip_pitch_1_idx, :])
                distance = torch.norm(robot.data.body_pos_w[0, hip_roll_1_idx] -
                                      robot.data.body_pos_w[0, hip_pitch_1_idx])

                print(f"  [Hip joint distance]: {distance:.4f} m")
                print(f"  [hip_roll_1 force]: {hip_roll_1_force:.3f} N")
                print(f"  [hip_pitch_1 force]: {hip_pitch_1_force:.3f} N")

                # Check for collision (threshold: 1N for 1kg robot)
                if hip_roll_1_force > 1.0 or hip_pitch_1_force > 1.0:
                    print(f"  [HIP COLLISION DETECTED]!")
                    print(
                        f"  hip_roll_1 position: {robot.data.body_pos_w[0, hip_roll_1_idx]}"
                    )
                    print(
                        f"  hip_pitch_1 position: {robot.data.body_pos_w[0, hip_pitch_1_idx]}"
                    )
                elif distance < 0.05:  # Less than 5cm
                    print(f"  [Warning]  Hip joints very close together!")
                elif distance < 0.1:  # Less than 10cm
                    print(f"  [Warning]  Hip joints close together!")
                else:
                    print(f"  [OK] No hip collision detected")
            else:
                print(
                    f"  [?] Could not find hip joints. Available bodies: {robot.data.body_names}"
                )

            # === CENTER OF MASS AND SUPPORT POLYGON CHECK ===
            body_positions = robot.data.body_pos_w[0]  # (num_links, 3)
            print(f"  [DEBUG] body_positions.shape: {body_positions.shape}")
            body_masses = robot.data.default_mass[0].to(
                body_positions.device)  # (num_links,)
            total_mass = body_masses.sum()
            com = (body_positions *
                   body_masses[:, None]).sum(dim=0) / total_mass
            print(f"  [CoM] Robot center of mass: {com}")

            # Find feet (ankle) positions
            feet_indices = [
                i for i, name in enumerate(robot.data.body_names)
                if "ankle" in name.lower()
            ]
            feet_positions = body_positions[feet_indices]
            print(f"  [Feet] Feet positions: {feet_positions}")

            # Project CoM and feet to XY plane
            com_xy = com[:2]
            feet_xy = feet_positions[:, :2]
            min_xy = feet_xy.min(dim=0).values
            max_xy = feet_xy.max(dim=0).values
            in_support = ((com_xy >= min_xy) & (com_xy <= max_xy)).all()
            print(f"  [CoM Support] CoM above support polygon: {in_support}")

        with torch.inference_mode():
            actions = policy(obs)
            print(f"[CURRENT ACTIONS] step {step_count}: {actions}")

            # Accumulate actions data
            all_actions_data.append(actions)  # Take first environment's actions

            obs, _, reset_buf, _ = env.step(actions)
            #print(f"[OBS] step {step_count}: {obs}")
            #print(f"[OBS_shape] step {step_count}: {obs.shape}")
            #print(f"[OBS_last_39] step {step_count}: {obs[0, -39:]}")
            obs_to_save = obs[0, -39:][9:19]
            print(f"[OBS_joint_dos] step {step_count}: {obs_to_save}")

            # Check if reset occurred and clear accumulated data
            if reset_buf[0].item() and not last_reset_buf[0].item():
                print(f"[RESET] Clearing accumulated data at step {step_count}")
                all_obs_data = []
                all_actions_data = []
                step_count = 0  # Reset step counter

            last_reset_buf = reset_buf.clone()

            # Accumulate data
            all_obs_data.append(obs_to_save)

            # Only save if we have data to save
            if len(all_obs_data) > 0:
                # Concatenate and save to one file
                combined_obs_data = torch.stack(all_obs_data)
                torch.save(combined_obs_data, "all_obs_data.pt")

            if len(all_actions_data) > 0:
                # Concatenate and save actions to one file
                combined_actions_data = torch.stack(all_actions_data)
                torch.save(combined_actions_data, "all_actions_data.pt")


if __name__ == '__main__':
    play()
    simulation_app.close()

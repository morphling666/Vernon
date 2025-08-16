#!/usr/bin/env python3

# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause
"""Script to check the initial pose of Riolu humanoid robot without gravity."""

import argparse

from isaaclab.app import AppLauncher

# create argparser
parser = argparse.ArgumentParser(
    description="Check initial pose of Riolu humanoid robot.")
# append AppLauncher cli args
AppLauncher.add_app_launcher_args(parser)
# parse the arguments
args_cli = parser.parse_args()
# launch omniverse app
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app
"""Rest everything follows."""

import torch
import isaacsim.core.utils.prims as prim_utils

import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation
from legged_lab.assets.anybotics import RIOLU_HUMANOID_METAL_FOOT_CFG


def design_scene():
    """Designs the scene by spawning ground plane, light, and the robot."""
    # Ground-plane
    cfg_ground = sim_utils.GroundPlaneCfg()
    cfg_ground.func("/World/defaultGroundPlane", cfg_ground)

    # spawn distant light
    cfg_light_distant = sim_utils.DistantLightCfg(
        intensity=3000.0,
        color=(0.75, 0.75, 0.75),
    )
    cfg_light_distant.func("/World/lightDistant",
                           cfg_light_distant,
                           translation=(1, 0, 10))

    # create a new xform prim for the robot
    prim_utils.create_prim("/World/Robot", "Xform")

    # Configure robot with gravity disabled
    robot_cfg = RIOLU_HUMANOID_METAL_FOOT_CFG.copy()
    robot_cfg.spawn.rigid_props.disable_gravity = True  # Disable gravity

    # Spawn the robot
    robot_cfg.spawn.func("/World/Robot/riolu",
                         robot_cfg.spawn,
                         translation=(0.0, 0.0, 0.5))


def main():
    """Main function."""

    # Initialize the simulation context
    sim_cfg = sim_utils.SimulationCfg(dt=0.01, device=args_cli.device)
    sim = sim_utils.SimulationContext(sim_cfg)

    # Set main camera for better view of the robot
    sim.set_camera_view([2.0, 2.0, 1.5], [0.0, 0.0, 0.5])

    # Design scene by adding assets to it
    design_scene()

    # Create the robot articulation
    robot_cfg = RIOLU_HUMANOID_METAL_FOOT_CFG.copy()
    robot_cfg.spawn.rigid_props.disable_gravity = True  # Disable gravity
    robot = Articulation(robot_cfg.replace(prim_path="/World/Robot/riolu"))

    # Define scene entities
    scene_entities = {"robot": robot}

    # Play the simulator
    sim.reset()

    # Reset the robot to its initial state
    robot.reset()

    # Apply the initial joint positions from the config
    robot.write_joint_state_to_sim(position=robot.data.default_joint_pos,
                                   velocity=robot.data.default_joint_vel)

    # Print initial joint positions for verification
    print("\n[INFO]: Robot spawned successfully!")
    print(f"[INFO]: Robot base position: {robot.data.root_pos_w}")
    print(f"[INFO]: Robot base orientation (quat): {robot.data.root_quat_w}")

    # Get and print joint positions after applying initial state
    joint_names = robot.joint_names
    joint_positions = robot.data.joint_pos

    print("\n[INFO]: Expected joint positions from config:")
    init_joint_pos = robot_cfg.init_state.joint_pos
    for joint_name, expected_pos in init_joint_pos.items():
        print(
            f"  {joint_name}: {expected_pos:.4f} rad ({expected_pos * 180 / 3.14159:.2f} deg)"
        )

    print("\n[INFO]: Actual joint positions:")
    for i, (name,
            pos) in enumerate(zip(joint_names, joint_positions[0].tolist())):
        print(f"  {name}: {pos:.4f} rad ({pos * 180 / 3.14159:.2f} deg)")

    print("\n[INFO]: Gravity is disabled - robot will maintain its pose.")
    print("[INFO]: Use mouse to orbit around the robot and inspect the pose.")
    print("[INFO]: Press ESC or close window to exit.")

    # Simulate without physics stepping to maintain pose
    while simulation_app.is_running():
        # Just render - don't step physics to maintain exact pose
        sim.render()


if __name__ == "__main__":
    # run the main function
    main()
    # close sim app
    simulation_app.close()

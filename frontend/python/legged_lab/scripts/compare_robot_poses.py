#!/usr/bin/env python3

# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause
"""Script to compare robot poses - one with init_state vs one without."""

import argparse

from isaaclab.app import AppLauncher

# create argparser
parser = argparse.ArgumentParser(
    description="Compare robot poses with and without init_state.")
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
from legged_lab.assets.anybotics import RIOLU_HUMANOID_METAL_FOOT_CFG, MIT_HUMANOID_CFG
from legged_lab.assets.unitree import G1_CFG
from legged_lab.assets.anybotics import RIOLU_HUMANOID_V1_CFG


def design_scene():
    """Designs the scene by spawning ground plane, light, and robots."""
    # Ground-plane (plane geometry)
    plane_prim_path = "/World/groundPlane"
    sim_utils.GroundPlaneCfg().func(plane_prim_path, sim_utils.GroundPlaneCfg())

    # spawn distant light
    cfg_light_distant = sim_utils.DistantLightCfg(
        intensity=3000.0,
        color=(0.75, 0.75, 0.75),
    )
    cfg_light_distant.func("/World/lightDistant",
                           cfg_light_distant,
                           translation=(1, 0, 10))

    # create organization prims
    prim_utils.create_prim("/World/Robots", "Xform")

    # Riolu Humanoid V1 robot (far left)
    v1_cfg = RIOLU_HUMANOID_V1_CFG.copy()
    v1_cfg.spawn.rigid_props.disable_gravity = False  # Enable gravity
    v1_cfg.spawn.func("/World/Robots/riolu_v1_with_init",
                      v1_cfg.spawn,
                      translation=(-5.0, 0.0, 0.5))

    # Configure robot with gravity enabled
    robot_cfg = RIOLU_HUMANOID_METAL_FOOT_CFG.copy()
    robot_cfg.spawn.rigid_props.disable_gravity = False  # Enable gravity
    # Spawn first robot (left side) - will use init_state
    robot_cfg.spawn.func("/World/Robots/riolu_with_init",
                         robot_cfg.spawn,
                         translation=(-3.0, 0.0, 0.5))
    # Spawn second robot (center-left) - will use default (zero) positions
    robot_cfg.spawn.func("/World/Robots/riolu_default",
                         robot_cfg.spawn,
                         translation=(-1.0, 0.0, 0.5))
    # Configure and spawn G1 robot (center-right) - will use init_state
    g1_cfg = G1_CFG.copy()
    g1_cfg.spawn.rigid_props.disable_gravity = False  # Enable gravity
    g1_cfg.spawn.func("/World/Robots/g1_with_init",
                      g1_cfg.spawn,
                      translation=(1.0, 0.0, 1))
    # Configure and spawn MIT robot (right side) - will use init_state
    mit_cfg = MIT_HUMANOID_CFG.copy()
    mit_cfg.spawn.rigid_props.disable_gravity = False  # Enable gravity
    mit_cfg.spawn.func("/World/Robots/mit_with_init",
                       mit_cfg.spawn,
                       translation=(3.0, 0.0, 1))


def main():
    """Main function."""

    # Initialize the simulation context
    sim_cfg = sim_utils.SimulationCfg(dt=0.01, device=args_cli.device)
    sim = sim_utils.SimulationContext(sim_cfg)

    # Set main camera for better view of all four robots
    #sim.set_camera_view([3.0, 0.0, 2.0], [0.0, 0.0, 0.5])
    sim.set_camera_view([-4, 5.0, 2.0], [0.0, 0.0, 0.5])
    # Design scene by adding assets to it
    design_scene()

    # Create the robot articulations
    robot_cfg = RIOLU_HUMANOID_METAL_FOOT_CFG.copy()
    robot_cfg.spawn.rigid_props.disable_gravity = False  # Enable gravity

    # Riolu Humanoid V1 robot with init_state (far left)
    v1_cfg = RIOLU_HUMANOID_V1_CFG.copy()
    v1_cfg.spawn.rigid_props.disable_gravity = False
    riolu_v1_robot = Articulation(
        v1_cfg.replace(prim_path="/World/Robots/riolu_v1_with_init"))

    # Robot with init_state (left side)
    robot_with_init = Articulation(
        robot_cfg.replace(prim_path="/World/Robots/riolu_with_init"))

    # Robot with default pose (center-left)
    robot_default = Articulation(
        robot_cfg.replace(prim_path="/World/Robots/riolu_default"))

    # G1 robot with init_state (center-right)
    g1_cfg = G1_CFG.copy()
    g1_cfg.spawn.rigid_props.disable_gravity = False  # Enable gravity
    g1_robot = Articulation(
        g1_cfg.replace(prim_path="/World/Robots/g1_with_init"))

    # MIT robot with init_state (right side)
    mit_cfg = MIT_HUMANOID_CFG.copy()
    mit_cfg.spawn.rigid_props.disable_gravity = False  # Enable gravity
    mit_robot = Articulation(
        mit_cfg.replace(prim_path="/World/Robots/mit_with_init"))

    # Define scene entities
    scene_entities = {
        "riolu_v1_robot": riolu_v1_robot,
        "robot_with_init": robot_with_init,
        "robot_default": robot_default,
        "g1_robot": g1_robot,
        "mit_robot": mit_robot
    }

    # Play the simulator
    sim.reset()

    # Reset all robots
    riolu_v1_robot.reset()
    robot_with_init.reset()
    robot_default.reset()
    g1_robot.reset()
    mit_robot.reset()

    # Apply init_state to the left robots only
    riolu_v1_robot.write_joint_state_to_sim(
        position=riolu_v1_robot.data.default_joint_pos,
        velocity=riolu_v1_robot.data.default_joint_vel)
    robot_with_init.write_joint_state_to_sim(
        position=robot_with_init.data.default_joint_pos,
        velocity=robot_with_init.data.default_joint_vel)

    # Keep the center robot at default (zero) positions - do nothing

    # Apply init_state to the G1 robot (center-right)
    g1_robot.write_joint_state_to_sim(position=g1_robot.data.default_joint_pos,
                                      velocity=g1_robot.data.default_joint_vel)

    # Apply init_state to the MIT robot (right side)
    mit_robot.write_joint_state_to_sim(
        position=mit_robot.data.default_joint_pos,
        velocity=mit_robot.data.default_joint_vel)

    print("\n" + "=" * 80)
    print("ROBOT POSE COMPARISON")
    print("=" * 80)
    print("FAR LEFT:     Uses init_state from RIOLU_HUMANOID_METAL_FOOT_CFG")
    print("CENTER-LEFT:  Uses default (zero) joint positions")
    print("CENTER-RIGHT: Uses init_state from G1_CFG")
    print("FAR RIGHT:    Uses init_state from MIT_HUMANOID_CFG")
    print("=" * 80)

    # Print configured initial joint positions
    print("\n[INFO]: Expected joint positions from config (LEFT ROBOT):")
    init_joint_pos = robot_cfg.init_state.joint_pos
    for joint_name, expected_pos in init_joint_pos.items():
        print(
            f"  {joint_name}: {expected_pos:.4f} rad ({expected_pos * 180 / 3.14159:.2f} deg)"
        )

    # Print actual joint positions for both robots
    print("\n[INFO]: LEFT ROBOT (with init_state) - Actual joint positions:")
    joint_names = robot_with_init.joint_names
    joint_positions_left = robot_with_init.data.joint_pos
    for i, (name,
            pos) in enumerate(zip(joint_names,
                                  joint_positions_left[0].tolist())):
        print(f"  {name}: {pos:.4f} rad ({pos * 180 / 3.14159:.2f} deg)")
    # Print full joint_names and joint_pos
    import torch
    torch.set_printoptions(threshold=10000, linewidth=200)
    print("  joint_names:", joint_names)
    print("  joint_pos:", joint_positions_left)

    print("\n[INFO]: CENTER ROBOT (default pose) - Actual joint positions:")
    joint_names = robot_default.joint_names
    joint_positions_center = robot_default.data.joint_pos
    for i, (name, pos) in enumerate(
            zip(joint_names, joint_positions_center[0].tolist())):
        print(f"  {name}: {pos:.4f} rad ({pos * 180 / 3.14159:.2f} deg)")
    print("  joint_names:", joint_names)
    print("  joint_pos:", joint_positions_center)

    print(
        "\n[INFO]: RIGHT ROBOT (G1 with init_state) - Actual joint positions:")
    joint_names_g1 = g1_robot.joint_names
    joint_positions_g1 = g1_robot.data.joint_pos
    for i, (name, pos) in enumerate(
            zip(joint_names_g1, joint_positions_g1[0].tolist())):
        print(f"  {name}: {pos:.4f} rad ({pos * 180 / 3.14159:.2f} deg)")
    print("  joint_names:", joint_names_g1)
    print("  joint_pos:", joint_positions_g1)

    # Print configured initial joint positions for G1
    print(
        "\n[INFO]: Expected joint positions from G1_CFG (CENTER-RIGHT ROBOT):")
    g1_init_joint_pos = g1_cfg.init_state.joint_pos
    for joint_name, expected_pos in g1_init_joint_pos.items():
        print(
            f"  {joint_name}: {expected_pos:.4f} rad ({expected_pos * 180 / 3.14159:.2f} deg)"
        )

    print(
        "\n[INFO]: FAR RIGHT ROBOT (MIT with init_state) - Actual joint positions:"
    )
    joint_names_mit = mit_robot.joint_names
    joint_positions_mit = mit_robot.data.joint_pos
    for i, (name, pos) in enumerate(
            zip(joint_names_mit, joint_positions_mit[0].tolist())):
        print(f"  {name}: {pos:.4f} rad ({pos * 180 / 3.14159:.2f} deg)")
    print("  joint_names:", joint_names_mit)
    print("  joint_pos:", joint_positions_mit)

    # Print configured initial joint positions for MIT
    print(
        "\n[INFO]: Expected joint positions from MIT_HUMANOID_CFG (FAR RIGHT ROBOT):"
    )
    mit_init_joint_pos = mit_cfg.init_state.joint_pos
    for joint_name, expected_pos in mit_init_joint_pos.items():
        print(
            f"  {joint_name}: {expected_pos:.4f} rad ({expected_pos * 180 / 3.14159:.2f} deg)"
        )

    print(
        "\n[INFO]: FAR LEFT ROBOT (riolu_humanoid_v1 with init_state) - Actual joint positions:"
    )
    joint_names_v1 = riolu_v1_robot.joint_names
    joint_positions_v1 = riolu_v1_robot.data.joint_pos
    for i, (name, pos) in enumerate(
            zip(joint_names_v1, joint_positions_v1[0].tolist())):
        print(f"  {name}: {pos:.4f} rad ({pos * 180 / 3.14159:.2f} deg)")
    print("  v1_joint_names:", joint_names_v1)
    print("  v1_joint_pos:", joint_positions_v1)

    print("\n[INFO]: Gravity is enabled - robots will maintain their poses.")
    print("[INFO]: Use mouse to orbit around and compare the four robot poses.")
    print(
        "[INFO]: FAR LEFT = RIOLU with init_state, CENTER-LEFT = RIOLU default pose,"
    )
    print(
        "[INFO]: CENTER-RIGHT = G1 with init_state, FAR RIGHT = MIT with init_state"
    )
    print("[INFO]: Press ESC or close window to exit.")

    # Simulate without physics stepping to maintain poses
    while simulation_app.is_running():
        # Just render - don't step physics to maintain exact poses
        sim.render()


if __name__ == "__main__":
    # run the main function
    main()
    # close sim app
    simulation_app.close()

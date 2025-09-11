#!/usr/bin/env python3
"""
Debug script to test hip joint collision detection.
This script loads the riolu_humanoid_v1 robot and checks for collisions between hip_roll_1 and hip_pitch_1 joints.
"""

import torch
import isaaclab.sim as sim_utils
from isaaclab.scene import InteractiveScene
from isaaclab.assets import Articulation
from isaaclab.sensors import ContactSensor
from legged_lab.assets.anybotics import RIOLU_HUMANOID_V1_CFG
from legged_lab.utils.env_utils.scene import SceneCfg
from legged_lab.envs.base.base_config import BaseSceneCfg
import time


def main():
    """Test hip joint collision detection."""

    # Initialize simulation
    sim_cfg = sim_utils.SimulationCfg(
        device="cuda:0",
        dt=0.005,
        render_interval=4,
        physx=sim_utils.PhysxCfg(gpu_max_rigid_patch_count=10 * 2**15),
        physics_material=sim_utils.RigidBodyMaterialCfg(
            friction_combine_mode="multiply",
            restitution_combine_mode="multiply",
            static_friction=1.0,
            dynamic_friction=1.0,
        ),
    )
    sim = sim_utils.SimulationContext(sim_cfg)

    # Create scene configuration
    scene_cfg = SceneCfg(
        config=BaseSceneCfg(
            max_episode_length_s=20.0,
            num_envs=1,  # Single environment for debugging
            env_spacing=2.5,
            robot=RIOLU_HUMANOID_V1_CFG,
            terrain_type="generator",
            terrain_generator=None,  # No terrain for simple test
            max_init_terrain_level=5,
        ),
        physics_dt=0.005,
        step_dt=0.02)

    # Create scene
    scene = InteractiveScene(scene_cfg)
    sim.reset()

    # Get robot and contact sensor
    robot: Articulation = scene["robot"]
    contact_sensor: ContactSensor = scene.sensors["contact_sensor"]

    print("🤖 Robot loaded successfully!")
    print(f"Robot body names: {robot.data.body_names}")
    print(f"Robot joint names: {robot.data.joint_names}")

    # Find hip joints
    hip_roll_1_idx = None
    hip_pitch_1_idx = None

    for i, name in enumerate(robot.data.body_names):
        if "hip_roll_1" in name.lower():
            hip_roll_1_idx = i
            print(f"Found hip_roll_1 at index {i}: {name}")
        elif "hip_pitch_1" in name.lower():
            hip_pitch_1_idx = i
            print(f"Found hip_pitch_1 at index {i}: {name}")

    if hip_roll_1_idx is None or hip_pitch_1_idx is None:
        print("❌ Could not find hip joints!")
        print("Available bodies:")
        for i, name in enumerate(robot.data.body_names):
            print(f"  {i}: {name}")
        return

    print(
        f"\n📏 Initial distance between hip joints: {torch.norm(robot.data.body_pos_w[0, hip_roll_1_idx] - robot.data.body_pos_w[0, hip_pitch_1_idx]):.4f} m"
    )

    # Test different joint configurations
    test_configurations = [
        ("Default pose", None),
        ("Hip roll +30°", {
            "left_hip_roll_1": 0.5,
            "right_hip_roll_1": 0.5
        }),
        ("Hip roll -30°", {
            "left_hip_roll_1": -0.5,
            "right_hip_roll_1": -0.5
        }),
        ("Hip pitch +30°", {
            "left_hip_pitch_1": 0.5,
            "right_hip_pitch_1": 0.5
        }),
        ("Hip pitch -30°", {
            "left_hip_pitch_1": -0.5,
            "right_hip_pitch_1": -0.5
        }),
        ("Both +30°", {
            "left_hip_roll_1": 0.5,
            "right_hip_roll_1": 0.5,
            "left_hip_pitch_1": 0.5,
            "right_hip_pitch_1": 0.5
        }),
        ("Both -30°", {
            "left_hip_roll_1": -0.5,
            "right_hip_roll_1": -0.5,
            "left_hip_pitch_1": -0.5,
            "right_hip_pitch_1": -0.5
        }),
    ]

    for config_name, joint_offsets in test_configurations:
        print(f"\n🧪 Testing: {config_name}")

        # Set joint positions
        if joint_offsets:
            joint_pos = robot.data.default_joint_pos.clone()
            for joint_name, offset in joint_offsets.items():
                if joint_name in robot.data.joint_names:
                    joint_idx = robot.data.joint_names.index(joint_name)
                    joint_pos[0, joint_idx] += offset
                    print(
                        f"  Set {joint_name} to {joint_pos[0, joint_idx]:.3f}")

            robot.set_joint_position_target(joint_pos)
        else:
            # Use default pose
            robot.set_joint_position_target(robot.data.default_joint_pos)

        # Step simulation to settle
        for _ in range(100):  # 2 seconds at 50Hz
            robot.write_data_to_sim()
            sim.step(render=False)
            robot.update(0.005)
            contact_sensor.update(0.02)

        # Check collision and distance
        hip_roll_1_force = torch.norm(
            contact_sensor.data.net_forces_w[0, hip_roll_1_idx, :])
        hip_pitch_1_force = torch.norm(
            contact_sensor.data.net_forces_w[0, hip_pitch_1_idx, :])
        distance = torch.norm(robot.data.body_pos_w[0, hip_roll_1_idx] -
                              robot.data.body_pos_w[0, hip_pitch_1_idx])

        print(f"  Distance: {distance:.4f} m")
        print(f"  hip_roll_1 force: {hip_roll_1_force:.3f} N")
        print(f"  hip_pitch_1 force: {hip_pitch_1_force:.3f} N")

        # Check for collision (threshold: 5N)
        if hip_roll_1_force > 5.0 or hip_pitch_1_force > 5.0:
            print(f"  🚨 COLLISION DETECTED!")
            print(
                f"  hip_roll_1 position: {robot.data.body_pos_w[0, hip_roll_1_idx]}"
            )
            print(
                f"  hip_pitch_1 position: {robot.data.body_pos_w[0, hip_pitch_1_idx]}"
            )
        elif distance < 0.05:  # Less than 5cm
            print(f"  ⚠️  Joints very close together!")
        else:
            print(f"  ✅ No collision detected")

    print(f"\n🎯 Summary:")
    print(
        "If collisions are detected, the hip joints are too close together in the URDF."
    )
    print("This can prevent the robot from walking properly.")
    print("Solutions:")
    print(
        "1. Increase the distance between hip_roll_1 and hip_pitch_1 in the URDF"
    )
    print("2. Add collision geometry to prevent self-collisions")
    print("3. Adjust joint limits to prevent problematic configurations")


if __name__ == "__main__":
    main()

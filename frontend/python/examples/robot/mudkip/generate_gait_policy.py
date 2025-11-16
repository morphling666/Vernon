#!/usr/bin/env python3
"""
Generate walking gait and save as RL policy format
"""

import torch
import numpy as np
import math
import os
from typing import Dict, List, Tuple


class GaitPolicyGenerator:
    """
    Generate walking gait and format as RL policy
    """

    def __init__(self,
                 step_height: float = 0.1,
                 step_length: float = 0.05,
                 step_duration: float = 2.0,
                 dt: float = 0.02,
                 total_duration: float = 20.0):
        self.step_height = step_height
        self.step_length = step_length
        self.step_duration = step_duration
        self.dt = dt
        self.total_duration = total_duration

        # Leg phases for trotting gait
        self.leg_phases = [0.0, 0.5, 0.5,
                           0.0]  # RF and LB together, RB and LF together

        # Default standing pose (joint positions in radians)
        self.default_pose = {
            1: 0.0,
            2: -0.3,
            3: 0.6,  # Right Front leg (hip_roll, hip_pitch, knee)
            4: 0.0,
            5: -0.3,
            6: 0.6,  # Right Back leg
            7: 0.0,
            8: -0.3,
            9: 0.6,  # Left Front leg
            10: 0.0,
            11: -0.3,
            12: 0.6,  # Left Back leg
            13: 0.0,
            14: 0.0  # Tail and neck
        }

        # Joint limits
        self.joint_limits = {
            'hip_roll': (-math.pi / 4, math.pi / 4),
            'hip_pitch': (-math.pi / 2, math.pi / 2),
            'knee': (-math.pi / 2, math.pi / 2)
        }

    def generate_gait_trajectory(self) -> np.ndarray:
        """
        Generate complete gait trajectory
        
        Returns:
            actions: (T, 14) array of joint positions
        """
        num_steps = int(self.total_duration / self.dt)
        actions = np.zeros((num_steps, 14))

        print(f"Generating {num_steps} gait steps...")

        for step in range(num_steps):
            t = step * self.dt
            joint_positions = self._generate_step(t)

            # Store actions (joint positions)
            for joint_id, pos in joint_positions.items():
                if joint_id <= 14:
                    actions[step, joint_id - 1] = pos

            if step % 100 == 0:
                print(f"Generated step {step}/{num_steps}")

        return actions

    def _generate_step(self, t: float) -> Dict[int, float]:
        """Generate joint positions for one timestep"""
        cmd = self.default_pose.copy()

        # Generate gait for each leg
        for leg_id in range(4):
            # Calculate leg phase
            phase = (t % self.step_duration) / self.step_duration
            leg_phase = (phase + self.leg_phases[leg_id]) % 1.0

            # Determine swing or stance phase
            if leg_phase < 0.4:  # 40% swing, 60% stance
                # Swing phase - leg is off ground
                swing_progress = leg_phase / 0.4

                # Create swing trajectory (parabolic foot path)
                x_progress = swing_progress
                z_progress = 4 * swing_progress * (1 - swing_progress)

                # Calculate joint angles
                hip_roll = 0.0
                hip_pitch = -0.3 + x_progress * self.step_length * 20
                knee = 0.6 + z_progress * self.step_height * 10

                # Apply leg-specific adjustments
                if leg_id in [1, 3]:  # Back legs
                    hip_pitch *= -1
                if leg_id in [2, 3]:  # Left legs
                    hip_roll *= -1

            else:
                # Stance phase - leg supports body
                stance_progress = (leg_phase - 0.4) / 0.6

                hip_roll = 0.0
                hip_pitch = -0.3 - stance_progress * self.step_length * 20
                knee = 0.6

                # Apply leg-specific adjustments
                if leg_id in [1, 3]:  # Back legs
                    hip_pitch *= -1
                if leg_id in [2, 3]:  # Left legs
                    hip_roll *= -1

            # Clamp to joint limits
            hip_roll = self._clamp_angle(hip_roll, 'hip_roll')
            hip_pitch = self._clamp_angle(hip_pitch, 'hip_pitch')
            knee = self._clamp_angle(knee, 'knee')

            # Set joint positions for this leg
            joint_indices = [leg_id * 3 + 1, leg_id * 3 + 2, leg_id * 3 + 3]
            cmd[joint_indices[0]] = hip_roll
            cmd[joint_indices[1]] = hip_pitch
            # cmd[joint_indices[2]] = knee
            cmd[joint_indices[2]] = -hip_pitch
            print(
                f"leg_id={leg_id}, hip_roll={hip_roll}, hip_pitch={hip_pitch}, knee={knee}"
            )
        return cmd

    def _clamp_angle(self, angle: float, joint_type: str) -> float:
        """Clamp angle to joint limits"""
        min_angle, max_angle = self.joint_limits[joint_type]
        return max(min_angle, min(angle, max_angle))

    def create_simple_policy(self, actions: np.ndarray) -> Dict:
        """
        Create simple policy format from gait data
        """

        # Store the raw trajectory data
        policy_state = {
            'actions': actions,
            'gait_params': {
                'step_height': self.step_height,
                'step_length': self.step_length,
                'step_duration': self.step_duration,
                'dt': self.dt,
                'total_duration': self.total_duration
            }
        }

        return policy_state


def main():
    """Generate gait policy and save to file"""
    print("Generating walking gait policy...")

    # Create gait generator
    generator = GaitPolicyGenerator(step_height=0.1,
                                    step_length=0.05,
                                    step_duration=2.0,
                                    dt=0.02,
                                    total_duration=20.0)

    # Generate trajectory
    actions = generator.generate_gait_trajectory()

    print(f"Generated trajectory: {actions.shape[0]} steps")
    print(f"Actions shape: {actions.shape}")

    # Create simple policy
    policy_state = generator.create_simple_policy(actions)

    # Save policy
    output_path = os.path.join(os.path.dirname(__file__), 'assets', 'policy.pt')
    os.makedirs(os.path.dirname(output_path), exist_ok=True)

    torch.save(policy_state, output_path)
    print(f"Policy saved to: {output_path}")

    # Save raw trajectory data for reference
    trajectory_data = {
        'actions': actions,
        'dt': generator.dt,
        'gait_params': policy_state['gait_params']
    }

    trajectory_path = os.path.join(os.path.dirname(__file__), 'assets',
                                   'gait_trajectory.pt')
    torch.save(trajectory_data, trajectory_path)
    print(f"Raw trajectory saved to: {trajectory_path}")

    # Print some statistics
    print("\nGait Statistics:")
    print(f"Total duration: {generator.total_duration:.1f} seconds")
    print(f"Number of steps: {actions.shape[0]}")
    print(f"Step duration: {generator.step_duration:.1f} seconds")
    print(f"Control frequency: {1.0/generator.dt:.1f} Hz")

    print("\nJoint position ranges:")
    for i in range(14):
        joint_min = actions[:, i].min()
        joint_max = actions[:, i].max()
        print(f"  Joint {i+1}: [{joint_min:.3f}, {joint_max:.3f}] rad")


if __name__ == "__main__":
    main()

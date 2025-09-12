# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause
"""Reward functions for legged locomotion."""

from __future__ import annotations

import torch
import numpy as np
from typing import TYPE_CHECKING
from scipy.interpolate import PchipInterpolator

from isaaclab.managers import SceneEntityCfg
from isaaclab.sensors import ContactSensor
import isaaclab.utils.math as math_utils
from isaaclab.assets import Articulation

if TYPE_CHECKING:
    from legged_lab.envs.base.base_env import BaseEnv


def track_lin_vel_xy_yaw_frame_exp(
    env: BaseEnv,
    std: float,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    asset: Articulation = env.scene[asset_cfg.name]
    vel_yaw = math_utils.quat_rotate_inverse(
        math_utils.yaw_quat(asset.data.root_quat_w),
        asset.data.root_lin_vel_w[:, :3])
    lin_vel_error = torch.sum(
        torch.square(env.command_generator.command[:, :2] - vel_yaw[:, :2]),
        dim=1)
    return torch.exp(-lin_vel_error / std**2)


def track_lin_vel_xy_body_frame_exp(
    env: BaseEnv,
    std: float,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """Reward tracking of linear velocity commands in robot's body frame (xy axes) using exponential kernel.
    
    This reward encourages the robot to face the direction it's moving by tracking velocity in body frame.
    The x-axis of the body frame is typically the forward direction.
    """
    asset: Articulation = env.scene[asset_cfg.name]
    # Get velocity in body frame
    vel_body = asset.data.root_lin_vel_b[:, :2]  # xy components in body frame
    # Command is typically in world frame, convert to body frame for comparison
    command_world = env.command_generator.command[:, :2]
    command_body = math_utils.quat_rotate_inverse(
        asset.data.root_quat_w,
        torch.cat([command_world,
                   torch.zeros_like(command_world[:, :1])],
                  dim=1))[:, :2]
    lin_vel_error = torch.sum(torch.square(command_body - vel_body), dim=1)
    return torch.exp(-lin_vel_error / std**2)


def body_lin_vel_x_exp(
    env: BaseEnv,
    std: float,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """Reward forward velocity in robot's body frame (x-direction).
    
    This reward encourages the robot to move forward in its body frame, which helps ensure
    the robot faces the direction it's moving rather than crab-walking.
    """
    asset: Articulation = env.scene[asset_cfg.name]
    # Get forward velocity command magnitude
    command_magnitude = torch.norm(env.command_generator.command[:, :2], dim=1)
    # Get forward velocity in body frame (x-direction)
    forward_vel = asset.data.root_lin_vel_b[:, 0]
    # Reward forward velocity proportional to command magnitude
    reward = torch.where(
        command_magnitude > 0.1,
        torch.exp(-torch.square(command_magnitude - forward_vel) / std**2),
        torch.zeros_like(forward_vel))
    return reward


def track_ang_vel_z_world_exp(
    env: BaseEnv,
    std: float,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    asset: Articulation = env.scene[asset_cfg.name]
    ang_vel_error = torch.square(env.command_generator.command[:, 2] -
                                 asset.data.root_ang_vel_w[:, 2])
    return torch.exp(-ang_vel_error / std**2)


def lin_vel_z_l2(
    env: BaseEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    asset: Articulation = env.scene[asset_cfg.name]
    return torch.square(asset.data.root_lin_vel_b[:, 2])


def ang_vel_xy_l2(
    env: BaseEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    asset: Articulation = env.scene[asset_cfg.name]
    return torch.sum(torch.square(asset.data.root_ang_vel_b[:, :2]), dim=1)


def energy(
    env: BaseEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    asset: Articulation = env.scene[asset_cfg.name]
    reward = torch.norm(torch.abs(asset.data.applied_torque *
                                  asset.data.joint_vel),
                        dim=-1)
    return reward


def joint_acc_l2(
    env: BaseEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    asset: Articulation = env.scene[asset_cfg.name]
    return torch.sum(torch.square(asset.data.joint_acc[:, asset_cfg.joint_ids]),
                     dim=1)


def action_rate_l2(env: BaseEnv) -> torch.Tensor:
    buffer = env.action_buffer._circular_buffer.buffer
    if buffer.shape[1] < 2:
        # If buffer has less than 2 elements, return zero reward
        return torch.zeros(env.num_envs, device=env.device)
    return torch.sum(torch.square(buffer[:, -1, :] - buffer[:, -2, :]), dim=1)


def undesired_contacts(env: BaseEnv, threshold: float,
                       sensor_cfg: SceneEntityCfg) -> torch.Tensor:
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    net_contact_forces = contact_sensor.data.net_forces_w_history
    is_contact = torch.max(torch.norm(net_contact_forces[:, :,
                                                         sensor_cfg.body_ids],
                                      dim=-1),
                           dim=1)[0] > threshold
    return torch.sum(is_contact, dim=1)


def joint_symmetry(
    env: BaseEnv,
    std: float,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    asset: Articulation = env.scene[asset_cfg.name]
    joint_error = torch.abs(
        asset.data.joint_pos[:, asset_cfg.joint_ids[0]] -
        asset.data.default_joint_pos[:, asset_cfg.joint_ids[0]] +
        asset.data.joint_pos[:, asset_cfg.joint_ids[1]] -
        asset.data.default_joint_pos[:, asset_cfg.joint_ids[1]])
    return torch.exp(-joint_error / std**2)


def fly(env: BaseEnv, threshold: float,
        sensor_cfg: SceneEntityCfg) -> torch.Tensor:
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    net_contact_forces = contact_sensor.data.net_forces_w_history
    is_contact = torch.max(torch.norm(net_contact_forces[:, :,
                                                         sensor_cfg.body_ids],
                                      dim=-1),
                           dim=1)[0] > threshold
    return torch.sum(is_contact, dim=-1) < 0.5


def flat_orientation_l2(
    env: BaseEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    asset: Articulation = env.scene[asset_cfg.name]
    return torch.sum(torch.square(asset.data.projected_gravity_b[:, :2]), dim=1)


def is_terminated(env: BaseEnv) -> torch.Tensor:
    """Penalize terminated episodes that don't correspond to episodic timeouts."""
    return env.reset_buf * ~env.time_out_buf


def feet_air_time_positive_biped(env: BaseEnv, threshold: float,
                                 sensor_cfg: SceneEntityCfg) -> torch.Tensor:
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    air_time = contact_sensor.data.current_air_time[:, sensor_cfg.body_ids]
    contact_time = contact_sensor.data.current_contact_time[:,
                                                            sensor_cfg.body_ids]
    in_contact = contact_time > 0.0
    in_mode_time = torch.where(in_contact, contact_time, air_time)
    single_stance = torch.sum(in_contact.int(), dim=1) == 1
    reward = torch.min(torch.where(single_stance.unsqueeze(-1), in_mode_time,
                                   0.0),
                       dim=1)[0]
    reward = torch.clamp(reward, max=threshold)
    return reward


def feet_slide(
    env: BaseEnv,
    sensor_cfg: SceneEntityCfg,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    contacts = contact_sensor.data.net_forces_w_history[:, :, sensor_cfg.
                                                        body_ids, :].norm(
                                                            dim=-1).max(
                                                                dim=1)[0] > 1.0
    asset: Articulation = env.scene[asset_cfg.name]
    body_vel = asset.data.body_lin_vel_w[:, asset_cfg.body_ids, :2]
    reward = torch.sum(body_vel.norm(dim=-1) * contacts, dim=1)
    return reward


def body_force(env: BaseEnv,
               sensor_cfg: SceneEntityCfg,
               threshold: float = 500,
               max_reward: float = 400) -> torch.Tensor:
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    reward = contact_sensor.data.net_forces_w[:, sensor_cfg.body_ids,
                                              2].norm(dim=-1)
    reward[reward < threshold] = 0
    reward[reward > threshold] -= threshold
    reward = reward.clamp(min=0, max=max_reward)
    return reward


def joint_deviation_l1(
    env: BaseEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    asset: Articulation = env.scene[asset_cfg.name]
    angle = asset.data.joint_pos[:, asset_cfg.
                                 joint_ids] - asset.data.default_joint_pos[:,
                                                                           asset_cfg
                                                                           .
                                                                           joint_ids]
    return torch.sum(torch.abs(angle), dim=1)


def joint_velocity_deviation_l1(
    env: BaseEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """
    Penalize the L1 deviation of joint velocities from zero (or a target value).
    This is analogous to joint_deviation_l1 but for velocities.
    """
    asset: Articulation = env.scene[asset_cfg.name]
    joint_vel = asset.data.joint_vel[:, asset_cfg.joint_ids]
    return torch.sum(torch.abs(joint_vel), dim=1)  # shape: [num_envs], L1 norm


def body_orientation_l2(
    env: BaseEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    asset: Articulation = env.scene[asset_cfg.name]
    body_orientation = math_utils.quat_rotate_inverse(
        asset.data.body_quat_w[:, asset_cfg.body_ids[0], :],
        asset.data.GRAVITY_VEC_W)
    return torch.sum(torch.square(body_orientation[:, :2]), dim=1)


def feet_stumble(env: BaseEnv, sensor_cfg: SceneEntityCfg) -> torch.Tensor:
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    return torch.any(
        torch.norm(contact_sensor.data.net_forces_w[:, sensor_cfg.body_ids, :2],
                   dim=2) > 5 *
        torch.abs(contact_sensor.data.net_forces_w[:, sensor_cfg.body_ids, 2]),
        dim=1)


def feet_too_near_humanoid(env: BaseEnv,
                           asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
                           threshold: float = 0.2) -> torch.Tensor:
    assert len(asset_cfg.body_ids) == 2
    asset: Articulation = env.scene[asset_cfg.name]
    feet_pos = asset.data.body_pos_w[:, asset_cfg.body_ids, :]
    distance = torch.norm(feet_pos[:, 0] - feet_pos[:, 1], dim=-1)
    return (threshold - distance).clamp(min=0)


def alternating_gait_reward(env: BaseEnv,
                            sensor_cfg: SceneEntityCfg,
                            min_contact_time: float = 0.1) -> torch.Tensor:
    """Reward for alternating contact patterns between left and right feet.
    
    This encourages proper human-like walking by rewarding when one foot is in contact
    while the other is in the air, preventing ankle walking or shuffling.
    """
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    assert len(
        sensor_cfg.body_ids
    ) == 2, "This reward function requires exactly 2 feet (left and right)"

    # Get contact forces for left and right feet
    net_forces = contact_sensor.data.net_forces_w[:, sensor_cfg.body_ids, :]
    contact_forces = torch.norm(net_forces, dim=-1)  # Shape: [num_envs, 2]

    # Determine if feet are in contact (threshold of 1.0 N)
    in_contact = contact_forces > 1.0
    left_contact = in_contact[:, 0]  # Left foot contact
    right_contact = in_contact[:, 1]  # Right foot contact

    # Reward alternating patterns: one foot in contact, other in air
    alternating = torch.logical_xor(left_contact, right_contact)

    # Additional reward for proper timing - use contact time
    contact_time = contact_sensor.data.current_contact_time[:,
                                                            sensor_cfg.body_ids]
    stable_contact = contact_time > min_contact_time  # At least min_contact_time seconds of contact

    # Combine alternating pattern with stable contact
    good_gait = alternating & (stable_contact[:, 0] | stable_contact[:, 1])

    # Extra penalty for both feet in air (flying) unless commanded velocity is very low
    both_in_air = ~(left_contact | right_contact)
    command_magnitude = torch.norm(env.command_generator.command[:, :2], dim=1)
    unwanted_flying = both_in_air & (command_magnitude > 0.1)

    # Final reward: positive for good gait, negative for unwanted flying
    reward = good_gait.float() - unwanted_flying.float()

    return reward


def optimal_stance_width(env: BaseEnv,
                         asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
                         optimal_width: float = 0.25,
                         tolerance: float = 0.05) -> torch.Tensor:
    """Reward for maintaining optimal stance width between feet.
    
    Encourages human-like foot spacing - not too close, not too far apart.
    """
    assert len(
        asset_cfg.body_ids
    ) == 2, "This reward function requires exactly 2 feet (left and right)"
    asset: Articulation = env.scene[asset_cfg.name]
    feet_pos = asset.data.body_pos_w[:, asset_cfg.body_ids, 1]

    # Calculate current distance between feet
    distance = torch.norm(feet_pos[:, 0] - feet_pos[:, 1], dim=-1)

    # Calculate how far from optimal width
    distance_error = torch.abs(distance - optimal_width)

    # Reward decreases exponentially as we move away from optimal width
    reward = torch.exp(-distance_error / tolerance)

    return reward


def create_phase_reward_functions(swing_duration: float = 0.3,
                                  stance_duration: float = 0.1,
                                  strict_relaxer: float = 0.1,
                                  stance_mode: str = "grounded",
                                  freq: int = 50):
    """Create phase-based reward functions for bipedal walking using PyTorch.
    
    This creates interpolation functions for foot force and velocity rewards based on gait phase.
    The methodology follows phase-based periodic motion for bipedal walking.
    
    Args:
        swing_duration: Duration of swing phase in seconds
        stance_duration: Duration of stance phase in seconds  
        strict_relaxer: Relaxation factor for phase transitions (0.0-1.0)
        stance_mode: "grounded", "aerial", or "zero" for stance behavior
        freq: Control frequency (Hz)
        
    Returns:
        Tuple of (right_phase_functions, left_phase_functions) where each contains
        [force_function, velocity_function] that accept PyTorch tensors
    """

    # Convert times from seconds to phase length
    right_swing = torch.tensor([0.0, swing_duration]) * freq
    first_dblstance = torch.tensor(
        [swing_duration, swing_duration + stance_duration]) * freq
    left_swing = torch.tensor([
        swing_duration + stance_duration, 2 * swing_duration + stance_duration
    ]) * freq
    second_dblstance = torch.tensor([
        2 * swing_duration + stance_duration, 2 *
        (swing_duration + stance_duration)
    ]) * freq

    r_frc_phase_points = torch.zeros((2, 8))
    r_vel_phase_points = torch.zeros((2, 8))
    l_frc_phase_points = torch.zeros((2, 8))
    l_vel_phase_points = torch.zeros((2, 8))

    # Right swing phase
    right_swing_relax_offset = (right_swing[1] -
                                right_swing[0]) * strict_relaxer
    l_frc_phase_points[0, 0] = r_frc_phase_points[
        0, 0] = right_swing[0] + right_swing_relax_offset
    l_frc_phase_points[0, 1] = r_frc_phase_points[
        0, 1] = right_swing[1] - right_swing_relax_offset
    l_vel_phase_points[0, 0] = r_vel_phase_points[
        0, 0] = right_swing[0] + right_swing_relax_offset
    l_vel_phase_points[0, 1] = r_vel_phase_points[
        0, 1] = right_swing[1] - right_swing_relax_offset
    # During right swing: penalize left velocity and right force, incentivize left force and right velocity
    l_vel_phase_points[1, :2] = r_frc_phase_points[1, :2] = -torch.ones(2)
    l_frc_phase_points[1, :2] = r_vel_phase_points[1, :2] = torch.ones(2)

    # First double stance phase
    dbl_stance_relax_offset = (first_dblstance[1] -
                               first_dblstance[0]) * strict_relaxer
    l_frc_phase_points[0, 2] = r_frc_phase_points[
        0, 2] = first_dblstance[0] + dbl_stance_relax_offset
    l_frc_phase_points[0, 3] = r_frc_phase_points[
        0, 3] = first_dblstance[1] - dbl_stance_relax_offset
    l_vel_phase_points[0, 2] = r_vel_phase_points[
        0, 2] = first_dblstance[0] + dbl_stance_relax_offset
    l_vel_phase_points[0, 3] = r_vel_phase_points[
        0, 3] = first_dblstance[1] - dbl_stance_relax_offset

    if stance_mode == "aerial":
        l_frc_phase_points[1, 2:4] = r_frc_phase_points[1, 2:4] = -torch.ones(2)
        l_vel_phase_points[1, 2:4] = r_vel_phase_points[1, 2:4] = torch.ones(2)
    elif stance_mode == "zero":
        l_frc_phase_points[1, 2:4] = r_frc_phase_points[1, 2:4] = torch.zeros(2)
        l_vel_phase_points[1, 2:4] = r_vel_phase_points[1, 2:4] = torch.zeros(2)
    else:  # grounded
        l_frc_phase_points[1, 2:4] = r_frc_phase_points[1, 2:4] = torch.ones(2)
        l_vel_phase_points[1, 2:4] = r_vel_phase_points[1, 2:4] = -torch.ones(2)

    # Left swing phase
    left_swing_relax_offset = (left_swing[1] - left_swing[0]) * strict_relaxer
    l_frc_phase_points[0, 4] = r_frc_phase_points[
        0, 4] = left_swing[0] + left_swing_relax_offset
    l_frc_phase_points[0, 5] = r_frc_phase_points[
        0, 5] = left_swing[1] - left_swing_relax_offset
    l_vel_phase_points[0, 4] = r_vel_phase_points[
        0, 4] = left_swing[0] + left_swing_relax_offset
    l_vel_phase_points[0, 5] = r_vel_phase_points[
        0, 5] = left_swing[1] - left_swing_relax_offset
    # During left swing: incentivize left velocity and right force, penalize left force and right velocity
    l_vel_phase_points[1, 4:6] = r_frc_phase_points[1, 4:6] = torch.ones(2)
    l_frc_phase_points[1, 4:6] = r_vel_phase_points[1, 4:6] = -torch.ones(2)

    # Second double stance phase
    dbl_stance_relax_offset = (second_dblstance[1] -
                               second_dblstance[0]) * strict_relaxer
    l_frc_phase_points[0, 6] = r_frc_phase_points[
        0, 6] = second_dblstance[0] + dbl_stance_relax_offset
    l_frc_phase_points[0, 7] = r_frc_phase_points[
        0, 7] = second_dblstance[1] - dbl_stance_relax_offset
    l_vel_phase_points[0, 6] = r_vel_phase_points[
        0, 6] = second_dblstance[0] + dbl_stance_relax_offset
    l_vel_phase_points[0, 7] = r_vel_phase_points[
        0, 7] = second_dblstance[1] - dbl_stance_relax_offset

    if stance_mode == "aerial":
        l_frc_phase_points[1, 6:] = r_frc_phase_points[1, 6:] = -torch.ones(2)
        l_vel_phase_points[1, 6:] = r_vel_phase_points[1, 6:] = torch.ones(2)
    elif stance_mode == "zero":
        l_frc_phase_points[1, 6:] = r_frc_phase_points[1, 6:] = torch.zeros(2)
        l_vel_phase_points[1, 6:] = r_vel_phase_points[1, 6:] = torch.zeros(2)
    else:  # grounded
        l_frc_phase_points[1, 6:] = r_frc_phase_points[1, 6:] = torch.ones(2)
        l_vel_phase_points[1, 6:] = r_vel_phase_points[1, 6:] = -torch.ones(2)

    # Extend data to three cycles for continuity
    total_cycle_length = r_frc_phase_points[0, -1] + dbl_stance_relax_offset

    r_frc_prev_cycle = r_frc_phase_points.clone()
    r_vel_prev_cycle = r_vel_phase_points.clone()
    l_frc_prev_cycle = l_frc_phase_points.clone()
    l_vel_prev_cycle = l_vel_phase_points.clone()

    r_frc_prev_cycle[0] = r_frc_phase_points[0] - total_cycle_length
    r_vel_prev_cycle[0] = r_vel_phase_points[0] - total_cycle_length
    l_frc_prev_cycle[0] = l_frc_phase_points[0] - total_cycle_length
    l_vel_prev_cycle[0] = l_vel_phase_points[0] - total_cycle_length

    r_frc_second_cycle = r_frc_phase_points.clone()
    r_vel_second_cycle = r_vel_phase_points.clone()
    l_frc_second_cycle = l_frc_phase_points.clone()
    l_vel_second_cycle = l_vel_phase_points.clone()

    r_frc_second_cycle[0] = r_frc_phase_points[0] + total_cycle_length
    r_vel_second_cycle[0] = r_vel_phase_points[0] + total_cycle_length
    l_frc_second_cycle[0] = l_frc_phase_points[0] + total_cycle_length
    l_vel_second_cycle[0] = l_vel_phase_points[0] + total_cycle_length

    # Concatenate all cycles
    r_frc_phase_points_repeated = torch.cat(
        [r_frc_prev_cycle, r_frc_phase_points, r_frc_second_cycle], dim=1)
    r_vel_phase_points_repeated = torch.cat(
        [r_vel_prev_cycle, r_vel_phase_points, r_vel_second_cycle], dim=1)
    l_frc_phase_points_repeated = torch.cat(
        [l_frc_prev_cycle, l_frc_phase_points, l_frc_second_cycle], dim=1)
    l_vel_phase_points_repeated = torch.cat(
        [l_vel_prev_cycle, l_vel_phase_points, l_vel_second_cycle], dim=1)

    # Create PyTorch interpolation functions
    def create_torch_interpolator(x_points, y_points):
        """Create a PyTorch-based interpolator function."""
        x_vals = x_points[0]  # Time points
        y_vals = y_points[1]  # Target values

        def interpolate(phase):
            # Ensure phase is a tensor and handle batch dimensions
            if not isinstance(phase, torch.Tensor):
                phase = torch.tensor(phase, dtype=torch.float32)

            # Handle scalar vs batch input
            if phase.dim() == 0:
                phase = phase.unsqueeze(0)

            # Ensure x_vals and y_vals are on the same device as phase
            x_vals_device = x_vals.to(phase.device)
            y_vals_device = y_vals.to(phase.device)

            # Vectorized interpolation using torch.searchsorted
            # Find the rightmost index where x_vals <= phase
            indices = torch.searchsorted(x_vals_device, phase, right=True)

            # Handle edge cases
            indices = torch.clamp(indices, 1, len(x_vals_device) - 1)

            # Get the two points for interpolation
            x0 = x_vals_device[indices - 1]
            x1 = x_vals_device[indices]
            y0 = y_vals_device[indices - 1]
            y1 = y_vals_device[indices]

            # Linear interpolation
            t = (phase - x0) / (x1 - x0 + 1e-8
                               )  # Add small epsilon to avoid division by zero
            result = y0 * (1 - t) + y1 * t

            return result.squeeze() if phase.shape[0] == 1 else result

        return interpolate

    # Create the interpolator functions
    r_frc_phase_fn = create_torch_interpolator(r_frc_phase_points_repeated,
                                               r_frc_phase_points_repeated)
    r_vel_phase_fn = create_torch_interpolator(r_vel_phase_points_repeated,
                                               r_vel_phase_points_repeated)
    l_frc_phase_fn = create_torch_interpolator(l_frc_phase_points_repeated,
                                               l_frc_phase_points_repeated)
    l_vel_phase_fn = create_torch_interpolator(l_vel_phase_points_repeated,
                                               l_vel_phase_points_repeated)

    return [r_frc_phase_fn, r_vel_phase_fn], [l_frc_phase_fn, l_vel_phase_fn]


def foot_force_phase_reward(
    env: BaseEnv,
    sensor_cfg: SceneEntityCfg,
    weight: float = 0.15,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """Phase-based foot force reward for bipedal walking.
    
    Rewards appropriate foot ground reaction forces based on gait phase.
    During swing phase, penalize ground forces. During stance phase, reward ground forces.
    """
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    assert len(sensor_cfg.body_ids
              ) == 2, "This reward requires exactly 2 feet (left and right)"

    # Get foot forces
    net_forces = contact_sensor.data.net_forces_w[:, sensor_cfg.body_ids, :]
    left_force = torch.norm(net_forces[:, 0, :], dim=-1)  # Left foot force
    right_force = torch.norm(net_forces[:, 1, :], dim=-1)  # Right foot force

    # Get phase-based targets from interpolation functions
    right_clock, left_clock = env._phase_functions
    r_frc_fn, r_vel_fn = right_clock
    l_frc_fn, l_vel_fn = left_clock

    # Adaptive scaling based on robot mass
    asset: Articulation = env.scene[asset_cfg.name]
    robot_mass = torch.sum(asset.data.default_mass, dim=-1).to(env.device)
    desired_max_foot_frc = robot_mass * 9.8 * 0.5  # Half body weight per foot

    # Normalize forces to [-1, 1] range
    normed_left_frc = torch.clamp((left_force / desired_max_foot_frc) * 2 - 1,
                                  -1, 1)
    normed_right_frc = torch.clamp((right_force / desired_max_foot_frc) * 2 - 1,
                                   -1, 1)

    # Get phase-based targets from interpolation functions (now PyTorch-native)
    left_frc_clock = l_frc_fn(env._gait_phase)
    right_frc_clock = r_frc_fn(env._gait_phase)

    left_frc_score = torch.tanh(torch.pi / 4 * left_frc_clock * normed_left_frc)
    right_frc_score = torch.tanh(torch.pi / 4 * right_frc_clock *
                                 normed_right_frc)

    # Vectorized phase interpolation
    # phase_values = env._gait_phase.float() / env._gait_period  # Normalize to [0, 1]

    # Use vectorized interpolation (simplified approach)
    # For now, use a simple periodic function instead of the complex interpolation
    # This avoids the loop and is much faster
    # left_frc_targets = torch.sin(2 * torch.pi * phase_values)  # Simple periodic target
    # right_frc_targets = -torch.sin(2 * torch.pi * phase_values)  # Opposite phase

    # Calculate rewards using tanh function (like LearningHumanoidWalking)
    # left_frc_score = torch.tanh(torch.pi/4 * left_frc_targets * normed_left_frc)
    # right_frc_score = torch.tanh(torch.pi/4 * right_frc_targets * normed_right_frc)

    foot_frc_score = (left_frc_score + right_frc_score) / 2
    return weight * foot_frc_score


def foot_velocity_phase_reward(env: BaseEnv,
                               asset_cfg: SceneEntityCfg = SceneEntityCfg(
                                   "robot"),
                               weight: float = 0.15,
                               max_vel_scale: float = 0.2) -> torch.Tensor:
    """Phase-based foot velocity reward for bipedal walking.
    
    Rewards appropriate foot velocities based on gait phase.
    During swing phase, reward foot movement. During stance phase, penalize foot movement.
    """
    asset: Articulation = env.scene[asset_cfg.name]
    assert len(asset_cfg.body_ids
              ) == 2, "This reward requires exactly 2 feet (left and right)"

    # Get foot velocities
    foot_velocities = asset.data.body_lin_vel_w[:, asset_cfg.body_ids, :]
    left_vel = torch.norm(foot_velocities[:, 0, :],
                          dim=-1)  # Left foot velocity
    right_vel = torch.norm(foot_velocities[:, 1, :],
                           dim=-1)  # Right foot velocity

    desired_max_foot_vel = max_vel_scale

    # Normalize velocities to [-1, 1] range
    normed_left_vel = torch.clamp((left_vel / desired_max_foot_vel) * 2 - 1, -1,
                                  1)
    normed_right_vel = torch.clamp((right_vel / desired_max_foot_vel) * 2 - 1,
                                   -1, 1)

    # Get phase-based targets from interpolation functions
    right_clock, left_clock = env._phase_functions
    r_frc_fn, r_vel_fn = right_clock
    l_frc_fn, l_vel_fn = left_clock

    # Get phase-based targets from interpolation functions (now PyTorch-native)
    left_vel_clock = l_vel_fn(env._gait_phase)
    right_vel_clock = r_vel_fn(env._gait_phase)

    left_vel_score = torch.tanh(torch.pi / 4 * left_vel_clock * normed_left_vel)
    right_vel_score = torch.tanh(torch.pi / 4 * right_vel_clock *
                                 normed_right_vel)

    foot_vel_score = (left_vel_score + right_vel_score) / 2
    return weight * foot_vel_score


def foot_position_phase_reward(env: BaseEnv,
                               asset_cfg: SceneEntityCfg = SceneEntityCfg(
                                   "robot"),
                               weight: float = 0.15,
                               max_height: float = 0.05) -> torch.Tensor:
    """Phase-based foot position reward for bipedal walking.
    
    Rewards appropriate foot heights based on gait phase.
    During swing phase, reward foot lifting. During stance phase, reward foot on ground.
    This corresponds to _calc_foot_pos_clock_reward in LearningHumanoidWalking.
    """
    asset: Articulation = env.scene[asset_cfg.name]
    assert len(asset_cfg.body_ids
              ) == 2, "This reward requires exactly 2 feet (left and right)"

    # Get foot positions (height component)
    foot_positions = asset.data.body_pos_w[:, asset_cfg.body_ids, :]
    left_height = foot_positions[:, 0, 2]  # Left foot height
    right_height = foot_positions[:, 1, 2]  # Right foot height

    # Normalize heights to [0, 1] range (like LearningHumanoidWalking)
    normed_left_height = torch.clamp(left_height / max_height, 0, 1)
    normed_right_height = torch.clamp(right_height / max_height, 0, 1)

    # Convert to [-1, 1] range for consistency with other phase rewards
    normed_left_height = normed_left_height * 2 - 1
    normed_right_height = normed_right_height * 2 - 1

    # Get phase-based targets from interpolation functions
    right_clock, left_clock = env._phase_functions
    r_frc_fn, r_vel_fn = right_clock
    l_frc_fn, l_vel_fn = left_clock

    # Get phase-based targets from interpolation functions (now PyTorch-native)
    left_pos_clock = l_vel_fn(env._gait_phase)
    right_pos_clock = r_vel_fn(env._gait_phase)

    left_pos_score = torch.tanh(torch.pi / 4 * left_pos_clock *
                                normed_left_height)
    right_pos_score = torch.tanh(torch.pi / 4 * right_pos_clock *
                                 normed_right_height)

    foot_pos_score = left_pos_score + right_pos_score  # Sum like LearningHumanoidWalking
    return weight * foot_pos_score


def body_height_reward(
    env: BaseEnv,
    target_height: float = 0.8,
    std: float = 0.1,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """Reward for maintaining target body height during walking."""
    asset: Articulation = env.scene[asset_cfg.name]
    current_height = asset.data.root_pos_w[:, 2]
    height_error = torch.abs(current_height - target_height)
    return torch.exp(-height_error**2 / std**2)


def root_acceleration_penalty(
    env: BaseEnv,
    weight: float = 0.05,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """Penalty for excessive root accelerations (smoothness reward)."""
    asset: Articulation = env.scene[asset_cfg.name]
    # Approximate acceleration from velocity differences
    if not hasattr(env, '_prev_root_vel'):
        env._prev_root_vel = asset.data.root_lin_vel_w.clone()
        return torch.zeros(env.num_envs, device=env.device)

    root_acc = (asset.data.root_lin_vel_w - env._prev_root_vel) / env.step_dt
    env._prev_root_vel = asset.data.root_lin_vel_w.clone()

    acc_penalty = torch.norm(root_acc, dim=-1)
    return weight * acc_penalty


def joint_torque_penalty(
    env: BaseEnv,
    prev_torque: torch.Tensor,
    weight: float = 0.05,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """Penalty for torque changes to encourage smooth motions."""
    asset: Articulation = env.scene[asset_cfg.name]
    current_torque = asset.data.applied_torque

    if prev_torque is None:
        return torch.zeros(env.num_envs, device=env.device)

    torque_change = torch.norm(current_torque - prev_torque, dim=-1)
    return weight * torque_change


def adaptive_gait_timing(commanded_velocity: float,
                         target_step_length: float = 0.5,
                         min_frequency: float = 0.8,
                         max_frequency: float = 2.0) -> tuple:
    """Calculate adaptive gait timing based on commanded velocity.
    
    This function adjusts swing and stance durations to maintain reasonable step lengths
    across different walking speeds.
    
    Args:
        commanded_velocity: Desired forward velocity (m/s)
        target_step_length: Preferred step length (m) 
        min_frequency: Minimum step frequency (Hz)
        max_frequency: Maximum step frequency (Hz)
        
    Returns:
        Tuple of (swing_duration, stance_duration) in seconds
    """
    if commanded_velocity < 0.05:  # Standing/very slow
        return 0.4, 0.3  # Slower, more stable gait

    # Calculate required step frequency for target step length
    required_frequency = commanded_velocity / target_step_length

    # Clamp frequency to reasonable bounds
    step_frequency = max(min_frequency, min(max_frequency, required_frequency))

    # Calculate cycle time and phase durations
    cycle_time = 1.0 / step_frequency
    total_step_time = cycle_time / 2  # Each foot's cycle time

    # Swing typically 60-70% of step time, stance 30-40%
    swing_ratio = 0.65 if commanded_velocity > 0.3 else 0.6  # Longer swing at higher speeds

    swing_duration = total_step_time * swing_ratio
    stance_duration = total_step_time * (1 - swing_ratio)

    return swing_duration, stance_duration


def forward_movement_encouragement(
    env: BaseEnv,
    min_velocity: float = 0.1,
    std: float = 0.2,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """Reward for maintaining forward movement to prevent standing still behavior.
    
    This reward encourages the robot to keep moving forward when commanded to do so,
    preventing it from learning to stand still or shuffle in place.
    
    Args:
        min_velocity: Minimum forward velocity to encourage (m/s)
        std: Standard deviation for reward scaling
        asset_cfg: Robot asset configuration
    """
    asset: Articulation = env.scene[asset_cfg.name]

    # Get forward velocity in body frame (x-direction)
    forward_vel = asset.data.root_lin_vel_b[:, 0]

    # Get commanded velocity magnitude
    commanded_speed = torch.norm(env.command_generator.command[:, :2], dim=1)

    # Only reward forward movement when there's a significant command
    has_command = commanded_speed > 0.05

    # Reward based on how much forward velocity exceeds minimum
    velocity_excess = torch.clamp(forward_vel - min_velocity, min=0.0)

    # Exponential reward that increases with velocity excess
    reward = torch.exp(-velocity_excess / std)

    # Only apply reward when there's a command and robot is moving forward
    reward = torch.where(has_command & (forward_vel > 0.0), reward,
                         torch.zeros_like(reward))

    return reward


def foot_force_phase_reward_adaptive(
        env: BaseEnv,
        sensor_cfg: SceneEntityCfg,
        asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
        weight: float = 0.15,
        target_step_length: float = 0.5) -> torch.Tensor:
    """Adaptive phase-based foot force reward that adjusts timing based on commanded velocity.
    
    This version automatically adapts gait timing to match commanded speeds.
    Use this for more advanced training after basic gait is learned.
    """
    # Get current commanded velocity
    commanded_speed = torch.norm(env.command_generator.command[:, :2], dim=1)

    # For simplicity, use the mean commanded speed to set gait timing
    # In practice, you might want per-environment adaptive timing
    mean_speed = torch.mean(commanded_speed).item()

    # Calculate adaptive timing
    swing_duration, stance_duration = adaptive_gait_timing(
        mean_speed, target_step_length)

    # Initialize or update phase functions if timing changed
    if not hasattr(
            env, '_adaptive_gait_period') or env._adaptive_gait_period != int(
                2 * (swing_duration + stance_duration) * (1 / env.step_dt)):
        env._phase_functions = create_phase_reward_functions(
            swing_duration, stance_duration)
        env._gait_phase = torch.zeros(env.num_envs,
                                      device=env.device,
                                      dtype=torch.long)
        env._adaptive_gait_period = int(2 * (swing_duration + stance_duration) *
                                        (1 / env.step_dt))

    # Rest of the implementation is same as fixed timing version
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    assert len(sensor_cfg.body_ids
              ) == 2, "This reward requires exactly 2 feet (left and right)"

    # Get foot forces
    net_forces = contact_sensor.data.net_forces_w[:, sensor_cfg.body_ids, :]
    left_force = torch.norm(net_forces[:, 0, :], dim=-1)
    right_force = torch.norm(net_forces[:, 1, :], dim=-1)

    # Update gait phase - ensure proper tensor shape
    env._gait_phase = (env._gait_phase + 1) % env._adaptive_gait_period
    # Ensure we have the right shape for all environments
    if env._gait_phase.shape[0] != env.num_envs:
        env._gait_phase = torch.zeros(env.num_envs,
                                      device=env.device,
                                      dtype=torch.long)

    # Get phase-based targets
    right_clock, left_clock = env._phase_functions
    r_frc_fn, r_vel_fn = right_clock
    l_frc_fn, l_vel_fn = left_clock

    # Adaptive scaling
    asset: Articulation = env.scene[asset_cfg.name]
    robot_mass = torch.sum(asset.data.default_mass, dim=-1).to(env.device)
    desired_max_foot_frc = robot_mass * 9.8 * 0.5

    normed_left_frc = torch.clamp((left_force / desired_max_foot_frc) * 2 - 1,
                                  -1, 1)
    normed_right_frc = torch.clamp((right_force / desired_max_foot_frc) * 2 - 1,
                                   -1, 1)

    # Get phase targets - ensure proper vectorization
    phase_values = env._gait_phase.cpu().numpy()
    # Ensure it's always a 1D array
    if phase_values.ndim == 0:
        phase_values = np.array([phase_values])
    elif phase_values.ndim > 1:
        phase_values = phase_values.flatten()

    # Generate targets for all environments
    left_frc_targets = torch.zeros(env.num_envs,
                                   device=env.device,
                                   dtype=torch.float32)
    right_frc_targets = torch.zeros(env.num_envs,
                                    device=env.device,
                                    dtype=torch.float32)

    for i, phase in enumerate(phase_values):
        if i < env.num_envs:  # Safety check
            # Ensure scalar values from interpolation functions
            left_val = l_frc_fn(float(phase))
            right_val = r_frc_fn(float(phase))
            # Convert to scalar if needed (handles 0-dimensional arrays)
            left_frc_targets[i] = float(np.asarray(left_val).item())
            right_frc_targets[i] = float(np.asarray(right_val).item())

    # Calculate rewards
    left_frc_score = torch.tanh(torch.pi / 4 * left_frc_targets *
                                normed_left_frc)
    right_frc_score = torch.tanh(torch.pi / 4 * right_frc_targets *
                                 normed_right_frc)

    foot_frc_score = (left_frc_score + right_frc_score) / 2
    return weight * foot_frc_score


def body_moving_x_world(
    env: BaseEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    asset: Articulation = env.scene[asset_cfg.name]
    x_vel = asset.data.root_lin_vel_w[:, 0]
    return (torch.abs(x_vel) > 0.01).float()


def body_moving_negative_y_world(
    env: BaseEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """
    Returns a continuous reward based on forward velocity in world frame (negative Y direction).
    This encourages smooth, consistent forward movement rather than binary on/off behavior.
    """
    asset: Articulation = env.scene[asset_cfg.name]
    y_vel = asset.data.root_lin_vel_w[:, 1]

    # Reward for moving forward (negative Y velocity)
    # Use a smooth reward function that peaks around the target velocity
    target_velocity = -0.15  # Target forward velocity
    velocity_error = torch.abs(y_vel - target_velocity)

    # Exponential reward that peaks at target velocity
    reward = torch.exp(-velocity_error / 0.1)  # 0.1 is the standard deviation

    # Only give positive reward for forward movement
    reward = torch.where(y_vel < 0, reward, torch.zeros_like(reward))

    return reward


def zero_yaw_reward(env: BaseEnv,
                    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
                    std: float = 0.2) -> torch.Tensor:
    """
    Reward for keeping the robot's yaw (heading) close to zero.
    Uses an exponential kernel: reward = exp(-yaw^2 / std^2)
    Args:
        env: The environment instance.
        asset_cfg: SceneEntityCfg for the robot.
        std: Standard deviation for the exponential kernel (controls sharpness).
    Returns:
        Tensor of shape [num_envs], higher when yaw is near zero.
    """
    asset: Articulation = env.scene[asset_cfg.name]
    # Extract yaw from root_quat_w (world orientation quaternion)
    root_quat = asset.data.root_quat_w
    # Compute yaw angle (in radians)
    yaw = torch.atan2(
        2.0 *
        (root_quat[:, 0] * root_quat[:, 3] + root_quat[:, 1] * root_quat[:, 2]),
        1.0 - 2.0 * (root_quat[:, 2]**2 + root_quat[:, 3]**2))
    # Reward is maximal at yaw=0, decreases as |yaw| increases
    reward = torch.exp(-torch.square(yaw) / std**2)
    return reward


def hip_joint_collision_detector(
    env: BaseEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """
    Detects collisions between hip_roll_1 and hip_pitch_1 joints.
    This function helps identify if the joints are too close together and causing self-collisions.
    
    Returns:
        Tensor of shape [num_envs], 1.0 if collision detected, 0.0 otherwise.
    """
    asset: Articulation = env.scene[asset_cfg.name]

    # Get all body names to find hip joints
    body_names = asset.data.body_names

    # Find hip_roll_1 and hip_pitch_1 body indices
    hip_roll_1_idx = None
    hip_pitch_1_idx = None

    for i, name in enumerate(body_names):
        if "hip_roll_1" in name.lower():
            hip_roll_1_idx = i
        elif "hip_pitch_1" in name.lower():
            hip_pitch_1_idx = i

    if hip_roll_1_idx is None or hip_pitch_1_idx is None:
        print(
            f"WARNING: Could not find hip joints. Available bodies: {body_names}"
        )
        return torch.zeros(env.num_envs, device=env.device)

    # Get contact sensor data
    contact_sensor: ContactSensor = env.scene.sensors["contact_sensor"]

    # Check if these specific bodies are in contact
    # We need to check if hip_roll_1 is contacting hip_pitch_1 or vice versa
    net_forces = contact_sensor.data.net_forces_w

    # Check if either joint has significant contact forces (indicating collision)
    hip_roll_1_force = torch.norm(net_forces[:, hip_roll_1_idx, :], dim=-1)
    hip_pitch_1_force = torch.norm(net_forces[:, hip_pitch_1_idx, :], dim=-1)

    # Threshold for considering it a collision (adjust as needed)
    collision_threshold = 1.0  # Newtons (appropriate for 1kg robot)

    hip_roll_collision = hip_roll_1_force > collision_threshold
    hip_pitch_collision = hip_pitch_1_force > collision_threshold

    # Log collision information (only for first few environments to avoid spam)
    if env.sim_step_counter % 100 == 0:  # Log every 100 steps
        for env_idx in range(min(3, env.num_envs)):  # Only first 3 environments
            if hip_roll_collision[env_idx] or hip_pitch_collision[env_idx]:
                print(
                    f"🚨 HIP COLLISION DETECTED at step {env.sim_step_counter}, env {env_idx}:"
                )
                print(f"   hip_roll_1 force: {hip_roll_1_force[env_idx]:.3f} N")
                print(
                    f"   hip_pitch_1 force: {hip_pitch_1_force[env_idx]:.3f} N")
                print(
                    f"   hip_roll_1 position: {asset.data.body_pos_w[env_idx, hip_roll_1_idx]}"
                )
                print(
                    f"   hip_pitch_1 position: {asset.data.body_pos_w[env_idx, hip_pitch_1_idx]}"
                )

                # Calculate distance between joints
                distance = torch.norm(
                    asset.data.body_pos_w[env_idx, hip_roll_1_idx] -
                    asset.data.body_pos_w[env_idx, hip_pitch_1_idx])
                print(f"   Distance between joints: {distance:.4f} m")
                print("-" * 50)

    # Return 1.0 if collision detected, 0.0 otherwise
    collision_detected = hip_roll_collision | hip_pitch_collision
    return collision_detected.float()


def hip_joint_distance_monitor(
    env: BaseEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """
    Monitors the distance between hip_roll_1 and hip_pitch_1 joints.
    Returns a reward based on the distance - closer joints get higher reward (indicating potential collision).
    
    This helps identify if the joints are too close together.
    """
    asset: Articulation = env.scene[asset_cfg.name]

    # Get all body names to find hip joints
    body_names = asset.data.body_names

    # Find hip_roll_1 and hip_pitch_1 body indices
    hip_roll_1_idx = None
    hip_pitch_1_idx = None

    for i, name in enumerate(body_names):
        if "hip_roll_1" in name.lower():
            hip_roll_1_idx = i
        elif "hip_pitch_1" in name.lower():
            hip_pitch_1_idx = i

    if hip_roll_1_idx is None or hip_pitch_1_idx is None:
        return torch.zeros(env.num_envs, device=env.device)

    # Calculate distance between the two joints
    hip_roll_pos = asset.data.body_pos_w[:, hip_roll_1_idx, :]
    hip_pitch_pos = asset.data.body_pos_w[:, hip_pitch_1_idx, :]

    distance = torch.norm(hip_roll_pos - hip_pitch_pos, dim=-1)

    # Log distance information periodically
    if env.sim_step_counter % 500 == 0:  # Log every 500 steps
        avg_distance = torch.mean(distance).item()
        min_distance = torch.min(distance).item()
        max_distance = torch.max(distance).item()

        print(f"📏 HIP JOINT DISTANCE at step {env.sim_step_counter}:")
        print(f"   Average: {avg_distance:.4f} m")
        print(f"   Min: {min_distance:.4f} m")
        print(f"   Max: {max_distance:.4f} m")

        # Warning if joints are very close
        if min_distance < 0.05:  # Less than 5cm apart
            print(
                f"   ⚠️  WARNING: Joints are very close! Min distance: {min_distance:.4f} m"
            )
        print("-" * 50)

    # Return distance as reward (closer = higher reward, indicating potential collision)
    return distance


def target_velocity_world_reward(
    env: BaseEnv,
    target_velocity: list,
    std: float,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """Reward for tracking a specific velocity in world frame.
    
    This reward encourages the robot to match a target velocity vector in the world frame.
    The reward is highest when the robot's velocity matches the target velocity exactly.
    
    Args:
        env: The environment instance
        target_velocity: Target velocity vector [vx, vy, vz] in world frame
        std: Standard deviation for reward shaping (smaller = more strict)
        asset_cfg: Configuration for the robot asset
    
    Returns:
        Reward tensor with shape (num_envs,)
    """
    asset: Articulation = env.scene[asset_cfg.name]

    # Get current velocity in world frame
    current_velocity = asset.data.root_lin_vel_w[:, :3]  # [vx, vy, vz]

    # Convert target velocity to tensor
    target_vel_tensor = torch.tensor(target_velocity,
                                     device=env.device,
                                     dtype=torch.float32)
    target_vel_tensor = target_vel_tensor.unsqueeze(0).expand(env.num_envs, -1)

    # Calculate velocity error
    velocity_error = torch.sum(torch.square(current_velocity -
                                            target_vel_tensor),
                               dim=1)

    # Exponential reward based on error
    reward = torch.exp(-velocity_error / (std**2))

    return reward

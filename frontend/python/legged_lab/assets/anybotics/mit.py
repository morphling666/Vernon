# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause
"""Configuration for MIT Humanoid robot."""

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg
from legged_lab.assets import ISAAC_ASSET_DIR

MIT_HUMANOID_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=
        "C:/project/LeggedLab/legged_lab/assets/mit/urdf/humanoid_R_sf.usd",
        activate_contact_sensors=True,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            retain_accelerations=False,
            linear_damping=0.0,
            angular_damping=0.0,
            max_linear_velocity=1000.0,
            max_angular_velocity=1000.0,
            max_depenetration_velocity=1.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=True,
            solver_position_iteration_count=8,
            solver_velocity_iteration_count=4,
            fix_root_link=False,
        ),
        collision_props=sim_utils.CollisionPropertiesCfg(
            collision_enabled=True),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 1.0),
        joint_pos={
            # Leg joints (based on typical humanoid standing pose)
            "left_hip_yaw": 0.0,
            "left_hip_abad": 0.0,
            "left_hip_pitch": -0.3,
            "left_knee": 0.6,
            "left_ankle": -0.3,
            "right_hip_yaw": 0.0,
            "right_hip_abad": 0.0,
            "right_hip_pitch": -0.3,
            "right_knee": 0.6,
            "right_ankle": -0.3,

            # Arm joints (relaxed standing pose)
            "left_shoulder_pitch": 0.2,
            "left_shoulder_abad": 0.1,
            "left_shoulder_yaw": 0.0,
            "left_elbow": 0.5,
            "right_shoulder_pitch": 0.2,
            "right_shoulder_abad": -0.1,
            "right_shoulder_yaw": 0.0,
            "right_elbow": 0.5,
        },
        joint_vel={".*": 0.0},
    ),
    soft_joint_pos_limit_factor=0.95,
    actuators={
        "legs":
            ImplicitActuatorCfg(
                joint_names_expr=[
                    ".*_hip_yaw",
                    ".*_hip_abad",
                    ".*_hip_pitch",
                    ".*_knee",
                ],
                effort_limit_sim={
                    ".*_hip_yaw": 34.0,  # From URDF limits
                    ".*_hip_abad": 34.0,
                    ".*_hip_pitch": 72.0,
                    ".*_knee": 144.0,
                },
                velocity_limit_sim={
                    ".*_hip_yaw": 48.0,  # From URDF limits
                    ".*_hip_abad": 48.0,
                    ".*_hip_pitch": 40.0,
                    ".*_knee": 20.0,
                },
                stiffness={
                    ".*_hip_yaw": 150.0,
                    ".*_hip_abad": 150.0,
                    ".*_hip_pitch": 200.0,
                    ".*_knee": 300.0,
                },
                damping={
                    ".*_hip_yaw": 5.0,
                    ".*_hip_abad": 5.0,
                    ".*_hip_pitch": 5.0,
                    ".*_knee": 6.0,
                },
            ),
        "feet":
            ImplicitActuatorCfg(
                joint_names_expr=[".*_ankle"],
                effort_limit_sim={".*_ankle": 68.0},  # From URDF
                velocity_limit_sim={".*_ankle": 24.0},
                stiffness={".*_ankle": 100.0},
                damping={".*_ankle": 3.0},
            ),
        "arms":
            ImplicitActuatorCfg(
                joint_names_expr=[
                    ".*_shoulder_pitch",
                    ".*_shoulder_abad",
                    ".*_shoulder_yaw",
                    ".*_elbow",
                ],
                effort_limit_sim={
                    ".*_shoulder_pitch": 34.0,  # From URDF
                    ".*_shoulder_abad": 34.0,
                    ".*_shoulder_yaw": 34.0,
                    ".*_elbow": 55.0,
                },
                velocity_limit_sim={
                    ".*_shoulder_pitch": 48.0,  # From URDF
                    ".*_shoulder_abad": 48.0,
                    ".*_shoulder_yaw": 48.0,
                    ".*_elbow": 30.0,
                },
                stiffness={
                    ".*_shoulder_pitch": 100.0,
                    ".*_shoulder_abad": 50.0,
                    ".*_shoulder_yaw": 50.0,
                    ".*_elbow": 50.0,
                },
                damping={
                    ".*_shoulder_pitch": 2.0,
                    ".*_shoulder_abad": 2.0,
                    ".*_shoulder_yaw": 2.0,
                    ".*_elbow": 2.0,
                },
            ),
    },
)

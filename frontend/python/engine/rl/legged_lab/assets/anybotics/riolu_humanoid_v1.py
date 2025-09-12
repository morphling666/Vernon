# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause
"""Configuration for Riolu humanoid v1 robot."""

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg
from legged_lab.assets import ISAAC_ASSET_DIR

RIOLU_HUMANOID_V1_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=
        "C:/project/LeggedLab/legged_lab/assets/riolu_v1_2/riolu_merge_coll_noremove_lower_knee.usd",  # <-- update path if different
        activate_contact_sensors=True,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            retain_accelerations=False,
            linear_damping=0.0,
            angular_damping=0.0,
            max_linear_velocity=100.0,
            max_angular_velocity=100.0,
            max_depenetration_velocity=1.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=True,
            solver_position_iteration_count=
            6,  # Increased from 4 for better stability
            solver_velocity_iteration_count=
            2,  # Increased from 1 for better stability
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.253),
        joint_pos={
            # Leg joints based on riolu_merge.urdf joint names
            # Left leg joints
            "left_hip_pitch": 0.0,
            "left_hip_roll": 0.0,
            "left_hip_yaw": 0.0,
            "left_knee": 0.0,
            "left_ankle": 0.0,
            # Right leg joints
            "right_hip_pitch": 0.0,
            "right_hip_roll": 0.0,
            "right_hip_yaw": 0.0,
            "right_knee": 0.0,
            "right_ankle": 0.0,
        },
    ),
    soft_joint_pos_limit_factor=
    0.99,  # Reduced from 0.95 for more conservative limits
    actuators={
        "hip_pitch":
            ImplicitActuatorCfg(
                joint_names_expr=[".*hip_pitch"],
                effort_limit_sim=1.9,  # Increased from 120.0 for much more power
                velocity_limit_sim=
                20.0,  # Increased from 25.0 for faster movement
                stiffness=13.37,  # Increased from 1.0 for proper control
                damping=0.56,  # Increased from 1.0 for stability
                armature=0.027,
                friction=0.068),
        "hip_roll":
            ImplicitActuatorCfg(
                joint_names_expr=[".*hip_roll"],
                effort_limit_sim=1.9,  # Increased from 120.0 for much more power
                velocity_limit_sim=
                20.0,  # Increased from 25.0 for faster movement
                stiffness=13.37,  # Increased from 1.0 for proper control
                damping=0.56,  # Increased from 1.0 for stability
                armature=0.027,
                friction=0.068),
        "hip_yaw":
            ImplicitActuatorCfg(
                joint_names_expr=[".*hip_yaw"],
                effort_limit_sim=1.9,  # Increased from 80.0 for much more power
                velocity_limit_sim=
                20.0,  # Increased from 20.0 for faster movement
                stiffness=13.37,  # Increased from 1.0 for proper control
                damping=0.56,  # Increased from 1.0 for stability
                armature=0.027,
                friction=0.068),
        "knee":
            ImplicitActuatorCfg(
                joint_names_expr=[".*knee"],
                effort_limit_sim=
                1.9,  # Increased from 120.0 for much more power (knee needs most power)
                velocity_limit_sim=
                20.0,  # Increased from 25.0 for faster movement
                stiffness=13.37,  # Increased from 1.0 for proper control
                damping=0.56,  # Increased from 1.0 for stability
                armature=0.027,
                friction=0.068),
        "ankle":
            ImplicitActuatorCfg(
                joint_names_expr=[".*ankle"],
                effort_limit_sim=1.9,  # Increased from 100.0 for much more power
                velocity_limit_sim=
                20.0,  # Increased from 25.0 for faster movement
                stiffness=13.37,  # Increased from 1.0 for proper control
                damping=0.56,  # Increased from 1.0 for stability
                armature=0.027,
                friction=0.068),
    },
)

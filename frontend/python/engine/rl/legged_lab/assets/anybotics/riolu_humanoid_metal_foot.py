# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause
"""Configuration for Riolu humanoid robot."""

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg
from legged_lab.assets import ISAAC_ASSET_DIR

RIOLU_HUMANOID_METAL_FOOT_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=
        "C:/project/LeggedLab/legged_lab/assets/riolu_metal_foot/riolu_metal_foot2.usd",  # <-- update path if different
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
            enabled_self_collisions=False,
            solver_position_iteration_count=
            6,  # Increased from 4 for better stability
            solver_velocity_iteration_count=
            2,  # Increased from 1 for better stability
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.0),
        joint_pos={
            # More pronounced leg poses for clear visual differences
            # Left leg joints (positive X-axis)
            "left_hip": 0.0,
            "left_thigh": 0,  # Much more pronounced bend (28.6 deg)
            "left_knee": 0,  # Much more pronounced bend (34.4 deg)
            "left_ankle": 0,  # More pronounced ankle angle (-17.2 deg)
            # Right leg joints (negative X-axis - need opposite values)
            "right_hip": 0.0,
            "right_thigh": 0,  # Much more pronounced bend (-28.6 deg)
            "right_knee": 0,  # Much more pronounced bend (-34.4 deg)
            "right_ankle": 0,  # More pronounced ankle angle (17.2 deg)
            # Arms pointing downward for clear visual difference
            "left_shoulder": 0,  # Spread arms wider (-57.3 deg)
            "right_shoulder": 0,  # Spread arms wider (57.3 deg)
            "left_upper_arm": 1,  # Point arms downward (57.3 deg)
            "right_upper_arm": -1,  # Point arms downward (57.3 deg)
            "left_elbow": -0.0,  # Bend elbows down (-45.8 deg)
            "right_elbow": 0.0,  # Bend elbows down (-45.8 deg)
            # Waist slightly tilted for more dynamic pose
            "waist": 0.0,  # Slight forward lean (11.5 deg)
        },
    ),
    soft_joint_pos_limit_factor=
    0.9,  # Reduced from 0.95 for more conservative limits
    actuators={
        "legs":
            ImplicitActuatorCfg(
                joint_names_expr=[".*hip", ".*thigh", ".*knee", ".*waist"],
                effort_limit_sim=80.0,  # Increased from 50.0 for more power
                velocity_limit_sim=
                20.0,  # Increased from 15.0 for faster movement
                stiffness=200.0,  # Increased from 150.0 for better control
                damping=12.0,  # Increased from 10.0 for stability
            ),
        "feet":
            ImplicitActuatorCfg(
                joint_names_expr=[".*ankle"],
                effort_limit_sim=60.0,  # Increased from 30.0 for much more power
                velocity_limit_sim=
                20.0,  # Increased from 15.0 for faster movement
                stiffness=80.0,  # Increased from 25.0 for much better control
                damping=8.0,  # Increased from 5.0 for stability
            ),
        "arms":
            ImplicitActuatorCfg(
                joint_names_expr=[".*shoulder", ".*elbow", ".*upper_arm"],
                effort_limit_sim=25.0,  # Increased from 12.0 for more power
                velocity_limit_sim=
                20.0,  # Increased from 15.0 for faster movement
                stiffness=40.0,  # Increased from 20.0 for better control
                damping=5.0,  # Increased from 3.0 for stability
            ),
    },
)

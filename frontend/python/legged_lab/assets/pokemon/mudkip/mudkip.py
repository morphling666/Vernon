# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause
"""Configuration for Mudkip robot."""

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg
from legged_lab import LEGGED_LAB_ROOT_DIR
import math

print(
    f"path = {LEGGED_LAB_ROOT_DIR}/legged_lab/assets/pokemon/mudkip/urdf/mudkip.usd"
)
MUDKIP_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=
        f"{LEGGED_LAB_ROOT_DIR}/legged_lab/assets/pokemon/mudkip/urdf/mudkip.usd",  # <-- update path if different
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
            solver_position_iteration_count=4,
            solver_velocity_iteration_count=4),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.0),
        joint_pos={
            # Leg joints based on mudkip.urdf joint names
            # Right front leg joints
            "right_front_hip_roll": 0.0,
            "right_front_hip_pitch": -math.pi / 18,
            "right_front_knee": math.pi / 18,
            # Right back leg joints
            "right_back_hip_roll": 0.0,
            "right_back_hip_pitch": -math.pi / 18,
            "right_back_knee": math.pi / 18,
            # Left front leg joints
            "left_front_hip_roll": 0.0,
            "left_front_hip_pitch": -math.pi / 18,
            "left_front_knee": math.pi / 18,
            # Left back leg joints
            "left_back_hip_roll": 0.0,
            "left_back_hip_pitch": -math.pi / 18,
            "left_back_knee": math.pi / 18,
            # other joints
            "tail_bone": 0.0,
            "neck": 0.0,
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
                25.0,  # Increased from 25.0 for faster movement
                stiffness=13.37,  # Increased from 1.0 for proper control
                damping=0.56,  # Increased from 1.0 for stability
                armature=0.027,
                friction=0.068),
        "hip_roll":
            ImplicitActuatorCfg(
                joint_names_expr=[".*hip_roll"],
                effort_limit_sim=1.9,  # Increased from 120.0 for much more power
                velocity_limit_sim=
                25.0,  # Increased from 25.0 for faster movement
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
                25.0,  # Increased from 25.0 for faster movement
                stiffness=13.37,  # Increased from 1.0 for proper control
                damping=0.56,  # Increased from 1.0 for stability
                armature=0.027,
                friction=0.068),
        "tail":
            ImplicitActuatorCfg(
                joint_names_expr=[".*tail_bone"],
                effort_limit_sim=1.9,  # Increased from 100.0 for much more power
                velocity_limit_sim=
                25.0,  # Increased from 25.0 for faster movement
                stiffness=13.37,  # Increased from 1.0 for proper control
                damping=0.56,  # Increased from 1.0 for stability
                armature=0.027,
                friction=0.068),
        "neck":
            ImplicitActuatorCfg(
                joint_names_expr=[".*neck"],
                effort_limit_sim=1.9,  # Increased from 100.0 for much more power
                velocity_limit_sim=
                25.0,  # Increased from 25.0 for faster movement
                stiffness=13.37,  # Increased from 1.0 for proper control
                damping=0.56,  # Increased from 1.0 for stability
                armature=0.027,
                friction=0.068),
    },
)

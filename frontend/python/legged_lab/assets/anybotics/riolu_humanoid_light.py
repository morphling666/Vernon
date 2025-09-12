# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause
"""Configuration for Riolu humanoid robot."""

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg
from legged_lab.assets import ISAAC_ASSET_DIR

RIOLU_HUMANOID_LIGHT_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=
        "C:/project/LeggedLab/legged_lab/assets/riolu_light/riolu_light.usd",  # <-- update path if different
        activate_contact_sensors=True,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            retain_accelerations=False,
            linear_damping=0.1,
            angular_damping=0.1,
            max_linear_velocity=1000.0,
            max_angular_velocity=1000.0,
            max_depenetration_velocity=1.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,
            solver_position_iteration_count=8,
            solver_velocity_iteration_count=4,
            fix_root_link=False,
        ),
        collision_props=sim_utils.CollisionPropertiesCfg(
            collision_enabled=True),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.0),
        joint_pos={
            ".*hip": 0.0,
            ".*thigh": 0.1,
            ".*knee": 0.0,
            ".*ankle": -0.1,
            ".*shoulder": 0.0,
            ".*elbow": 0.0,
        },
    ),
    soft_joint_pos_limit_factor=0.95,
    actuators={
        "legs":
            ImplicitActuatorCfg(
                joint_names_expr=[".*hip", ".*thigh", ".*knee", ".*waist"],
                effort_limit_sim=60.0,
                velocity_limit_sim=10.0,
                stiffness=200.0,
                damping=5.0,
            ),
        "feet":
            ImplicitActuatorCfg(
                joint_names_expr=[".*ankle"],
                effort_limit_sim=50.0,
                velocity_limit_sim=10.0,
                stiffness=30.0,
                damping=2.0,
            ),
        "arms":
            ImplicitActuatorCfg(
                joint_names_expr=[
                    ".*shoulder", ".*elbow", ".*albow", ".*arm", ".*neck"
                ],
                effort_limit_sim=40.0,
                velocity_limit_sim=20.0,
                stiffness=50.0,
                damping=2.0,
            ),
    },
)

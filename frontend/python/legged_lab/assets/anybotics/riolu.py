# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause
"""Configuration for the Riolu quadruped robot."""

from isaaclab_assets.sensors.velodyne import VELODYNE_VLP_16_RAYCASTER_CFG

import isaaclab.sim as sim_utils
from isaaclab.actuators import DCMotorCfg
from isaaclab.assets.articulation import ArticulationCfg
from isaaclab.sensors import RayCasterCfg
from legged_lab.assets import ISAAC_ASSET_DIR

##
# Configuration - Actuators.
##

RIOLU_ACTUATOR_CFG = DCMotorCfg(
    #joint_names_expr=[".*hip", ".*thigh", ".*calf", ".*ankle"],
    #joint_names_expr=[".*hip", ".*thigh", ".*ankle"],
    joint_names_expr=[".*"],
    saturation_effort=100.0,
    effort_limit_sim=60.0,
    velocity_limit=10.0,
    stiffness={".*": 30.0},
    damping={".*": 1.0},
)
"""Basic DC motor config for Riolu legs."""

##
# Configuration - Articulation.
##

RIOLU_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path="C:/project/LeggedLab/legged_lab/assets/riolu/riolu.usd",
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
            solver_position_iteration_count=4,
            solver_velocity_iteration_count=0,
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.0),  # Adjust height based on your robot's leg length
        joint_pos={
            ".*hip": 0.0,
            ".*thigh": 0.1,
            #".*calf": 0.1,
            ".*ankle": -0.1,
        },
    ),
    actuators={"legs": RIOLU_ACTUATOR_CFG},
    soft_joint_pos_limit_factor=0.95,
)
"""Configuration of Riolu quadruped robot."""

##
# Configuration - Sensors (optional).
##

RIOLU_LIDAR_CFG = VELODYNE_VLP_16_RAYCASTER_CFG.replace(
    offset=RayCasterCfg.OffsetCfg(pos=(0.0, 0.0, 0.2), rot=(0.0, 0.0, 0.0,
                                                            1.0)))
"""Optional LiDAR sensor configuration for Riolu."""

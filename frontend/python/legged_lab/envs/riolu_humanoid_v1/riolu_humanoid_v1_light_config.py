from legged_lab.envs.base.base_env_config import (BaseEnvCfg, BaseAgentCfg,
                                                  RewardCfg)
from legged_lab.terrains import GRAVEL_TERRAINS_CFG, ROUGH_TERRAINS_CFG
from isaaclab.managers import RewardTermCfg as RewTerm
import legged_lab.mdp as mdp
from isaaclab.managers.scene_entity_cfg import SceneEntityCfg
from isaaclab.utils import configclass
from legged_lab.assets.anybotics import RIOLU_HUMANOID_V1_CFG
from legged_lab.envs.base.base_config import CommandsCfg, CommandRangesCfg
import math


@configclass
class RioluHumanoidV1LightRewardCfg(RewardCfg):
    # === PHASE-BASED REWARDS ===
    foot_force_phase = RewTerm(
        func=mdp.foot_force_phase_reward,
        weight=1,  # Same weight as LearningHumanoidWalking
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=[".*ankle.*"]),
            "asset_cfg":
                SceneEntityCfg("robot"),  # For adaptive mass scaling
        })

    foot_velocity_phase = RewTerm(
        func=mdp.foot_velocity_phase_reward,
        weight=0.0,  # Same weight as LearningHumanoidWalking
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle.*"]),
            "max_vel_scale": 0.4,  # Adaptive velocity scaling parameter
        })
    foot_position_phase = RewTerm(
        func=mdp.foot_position_phase_reward,
        weight=1,  # Same weight as LearningHumanoidWalking
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle.*"]),
            "max_height": 0.03,  # Maximum foot height for normalization
        })
    # Velocity tracking rewards for specific world frame velocity
    #track_lin_vel_xy_exp = RewTerm(func=mdp.track_lin_vel_xy_yaw_frame_exp, weight=5.0, params={"std": 0.2})
    #track_ang_vel_z_exp = RewTerm(func=mdp.track_ang_vel_z_world_exp, weight=1.5, params={"std": 0.5})

    # Custom velocity tracking for specific world frame velocity (0, 0.15, 0)
    #target_velocity_world = RewTerm(func=mdp.target_velocity_world_reward, weight=10.0, params={
    #    "target_velocity": [0.0, 0.15, 0.0],  # Target velocity in world frame (x, y, z)
    #    "std": 0.1,  # Standard deviation for reward shaping
    #    "asset_cfg": SceneEntityCfg("robot", body_names=".*base.*")
    #})

    # Add a simple positive reward for forward movement (body or root velocity in negative Y direction)
    forward_motion = RewTerm(func=mdp.body_moving_negative_y_world,
                             weight=10.0)  # Robot moves in -Y direction
    #side_motion = RewTerm(func=mdp.body_moving_x_world, weight=-2.0)  # Robot moves in -Y direction
    lin_vel_z_l2 = RewTerm(func=mdp.lin_vel_z_l2, weight=-3.0)
    ang_vel_xy_l2 = RewTerm(func=mdp.ang_vel_xy_l2, weight=-0.15)
    energy = RewTerm(func=mdp.energy, weight=-4e-3)
    dof_acc_l2 = RewTerm(func=mdp.joint_acc_l2, weight=-5e-8)
    action_rate_l2 = RewTerm(
        func=mdp.action_rate_l2,
        weight=-0.002)  # REDUCED: Allow more dynamic stepping motions
    undesired_contacts = RewTerm(func=mdp.undesired_contacts,
                                 weight=-1.0,
                                 params={
                                     "sensor_cfg":
                                         SceneEntityCfg(
                                             "contact_sensor",
                                             body_names="(?!.*ankle.*).*"),
                                     "threshold":
                                         1.0
                                 })
    fly = RewTerm(
        func=mdp.fly,
        weight=-1,
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=".*ankle.*"),
            "threshold":
                1.0
        })  # REDUCED: Allow brief double-support phases during stepping
    body_orientation_l2 = RewTerm(
        func=mdp.body_orientation_l2,
        params={"asset_cfg": SceneEntityCfg("robot", body_names=".*base.*")},
        weight=-3.0)  # Doubled to prevent forward lean
    flat_orientation_l2 = RewTerm(func=mdp.flat_orientation_l2,
                                  weight=-3.0)  # Increased to keep body upright
    termination_penalty = RewTerm(func=mdp.is_terminated, weight=-100.0)
    feet_air_time = RewTerm(func=mdp.feet_air_time_positive_biped,
                            weight=1,
                            params={
                                "sensor_cfg":
                                    SceneEntityCfg("contact_sensor",
                                                   body_names=".*ankle.*"),
                                "threshold":
                                    0.25
                            })  # Encourage foot lifting for stepping
    #alternating_gait = RewTerm(func=mdp.alternating_gait_reward, weight=1.5, params={"sensor_cfg": SceneEntityCfg("contact_sensor", body_names=".*ankle.*"), "min_contact_time": 0.1})  # INCREASED: Strong alternating step reward
    feet_slide = RewTerm(func=mdp.feet_slide,
                         weight=-0.1,
                         params={
                             "sensor_cfg":
                                 SceneEntityCfg("contact_sensor",
                                                body_names=".*ankle.*"),
                             "asset_cfg":
                                 SceneEntityCfg("robot", body_names=".*ankle.*")
                         })  # REDUCED: Allow natural stepping motion
    feet_force = RewTerm(func=mdp.body_force,
                         weight=-1e-3,
                         params={
                             "sensor_cfg":
                                 SceneEntityCfg("contact_sensor",
                                                body_names=".*ankle.*"),
                             "threshold":
                                 600,
                             "max_reward":
                                 500
                         })  # More lenient
    # feet_too_near = RewTerm(func=mdp.feet_too_near_humanoid, weight=-0.02, params={"asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle.*"]), "threshold": 0.08})  # REDUCED: Allow closer feet during stepping
    # step_frequency = RewTerm(func=mdp.step_frequency_reward, weight=0.3, params={"sensor_cfg": SceneEntityCfg("contact_sensor", body_names=".*ankle.*"), "target_freq": 1.5, "tolerance": 0.5})  # NEW: Would encourage human-like step frequency (function needs implementation)
    # optimal_stance_width = RewTerm(func=mdp.optimal_stance_width, weight=0.2, params={"asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle.*"]), "optimal_width": 0.12, "tolerance": 0.04})  # ENABLED: Encourage human-like stance width during stepping
    feet_stumble = RewTerm(func=mdp.feet_stumble,
                           weight=-2.0,
                           params={
                               "sensor_cfg":
                                   SceneEntityCfg("contact_sensor",
                                                  body_names=[".*ankle.*"])
                           })
    #dof_pos_limits = RewTerm(func=mdp.joint_pos_limits, weight=-2.0)
    #joint_velocity_deviation_hip_roll = RewTerm(func=mdp.joint_velocity_deviation_l1, weight=0.02, params={"asset_cfg": SceneEntityCfg("robot", joint_names=[".*hip_roll.*"])} )  # FURTHER REDUCED: Allow natural body movement during walking
    joint_deviation_hip = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.02,
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=[".*hip_roll.*"])
        })  # Allow natural body movement during walking
    joint_deviation_ankle = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.02,
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=[".*ankle.*"])
        })  # Allow natural arm swing
    joint_deviation_legs = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.005,
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=[".*hip_yaw.*"])
        })  # Allow full range stepping motions
    joint_deviation_hip_pitch = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.02,
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=[".*hip_pitch.*"])
        })  # Allow full range stepping motions
    #zero_yaw = RewTerm(func=mdp.zero_yaw_reward, weight=2.0, params={"std": 0.2})  # Keep yaw at zero (like reset_base yaw=0.0)

    # === PHASE-BASED REWARDS (ENABLED) ===
    # Phase-based foot force reward - rewards appropriate foot forces based on gait phase
    # foot_force_phase = RewTerm(
    #     func=mdp.foot_force_phase_reward,
    #     weight=0.15,  # Same weight as LearningHumanoidWalking
    #     params={
    #         "sensor_cfg": SceneEntityCfg("contact_sensor", body_names=[".*ankle.*"]),
    #         "asset_cfg": SceneEntityCfg("robot"),  # For adaptive mass scaling
    #     }
    # )

    # Phase-based foot velocity reward - rewards appropriate foot velocities based on gait phase
    # foot_velocity_phase = RewTerm(
    #     func=mdp.foot_velocity_phase_reward,
    #     weight=0.15,  # Same weight as LearningHumanoidWalking
    #     params={
    #         "sensor_cfg": SceneEntityCfg("contact_sensor", body_names=[".*ankle.*"]),
    #         "asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle.*"]),
    #         "max_vel_scale": 0.4,  # Adaptive velocity scaling parameter
    #     }
    # )

    # Phase-based foot position reward - rewards appropriate foot heights based on gait phase
    # foot_position_phase = RewTerm(
    #     func=mdp.foot_position_phase_reward,
    #     weight=0.15,  # Same weight as LearningHumanoidWalking
    #     params={
    #         "sensor_cfg": SceneEntityCfg("contact_sensor", body_names=[".*ankle.*"]),
    #         "asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle.*"]),
    #         "max_height": 0.05,  # Maximum foot height for normalization
    #     }
    # )


@configclass
class RioluHumanoidV1LightFlatEnvCfg(BaseEnvCfg):

    reward = RioluHumanoidV1LightRewardCfg()

    # Disable command generation - robot moves independently
    commands: CommandsCfg = CommandsCfg(
        resampling_time_range=(10.0, 10.0),
        rel_standing_envs=0.0,  # No standing environments
        rel_heading_envs=0.0,  # No heading environments
        heading_command=False,  # Disable heading commands
        heading_control_stiffness=0.0,
        debug_vis=False,
        ranges=CommandRangesCfg(
            lin_vel_x=(0.0, 0.0),  # No X movement commands
            lin_vel_y=(0.0, 0.0),  # No Y movement commands
            ang_vel_z=(0.0, 0.0),  # No turning commands
            heading=(0.0, 0.0)  # No heading commands
        ),
    )

    def __post_init__(self):
        super().__post_init__()
        self.scene.height_scanner.prim_body_name = "base_link"
        self.scene.robot = RIOLU_HUMANOID_V1_CFG
        self.scene.terrain_type = "generator"
        self.scene.terrain_generator = GRAVEL_TERRAINS_CFG

        # Improved robot configuration
        self.robot.terminate_contacts_body_names = [".*hip_roll.*"]
        self.robot.feet_body_names = [".*ankle.*"]

        # CRITICAL: Balance action limits for healthy training
        # Policy naturally outputs larger values (hundreds), so we need reasonable clipping
        # With step_dt = 0.02s, max position change per step = 6.28 * 0.02 = 0.126 rad
        # Allow policy to output reasonable actions without excessive clipping
        #self.robot.action_scale = 0.01  # Keep small for safety
        #self.normalization.clip_actions = 15.0  # Increased from 10.0 - give policy more room to learn

        # Reduced domain randomization for more stable training
        self.domain_rand.events.add_base_mass.params["asset_cfg"].body_names = [
            ".*base.*"
        ]
        self.domain_rand.events.add_base_mass.params[
            "mass_distribution_params"] = (-0.1, 0.1
                                          )  # Reduced from (-0.2, 0.5)

        # Reduce reset randomization for more stable initial conditions
        self.domain_rand.events.reset_base.params["pose_range"]["x"] = (
            -0.1, 0.1)  # Reduced from (-0.5, 0.5)
        self.domain_rand.events.reset_base.params["pose_range"]["y"] = (
            -0.1, 0.1)  # Reduced from (-0.5, 0.5)
        self.domain_rand.events.reset_base.params["pose_range"]["yaw"] = (
            0.0, 0.0)  # Always face positive X-axis
        self.domain_rand.events.reset_base.params["velocity_range"]["x"] = (
            -0.1, 0.1)  # Reduced from (-0.5, 0.5)
        self.domain_rand.events.reset_base.params["velocity_range"]["y"] = (
            -0.1, 0.1)  # Reduced from (-0.5, 0.5)
        self.domain_rand.events.reset_base.params["velocity_range"]["z"] = (
            -0.1, 0.1)  # Reduced from (-0.5, 0.5)
        self.domain_rand.events.reset_base.params["velocity_range"]["roll"] = (
            -0.1, 0.1)  # Reduced from (-0.5, 0.5)
        self.domain_rand.events.reset_base.params["velocity_range"]["pitch"] = (
            -0.1, 0.1)  # Reduced from (-0.5, 0.5)
        self.domain_rand.events.reset_base.params["velocity_range"]["yaw"] = (
            -0.1, 0.1)  # Reduced from (-0.5, 0.5)

        # ADJUST PUSH PARAMETERS FOR SMALL ROBOT
        # Reduce push intensity to match robot's walking speed (0.2 m/s)
        self.domain_rand.events.push_robot.params["velocity_range"]["x"] = (
            -0.1, 0.1)  # Reduced from (-1.0, 1.0) - 10% of walking speed
        self.domain_rand.events.push_robot.params["velocity_range"]["y"] = (
            -0.1, 0.1)  # Reduced from (-1.0, 1.0) - 10% of walking speed
        # Make pushes less frequent to give robot time to recover
        self.domain_rand.events.push_robot.interval_range_s = (
            15.0, 25.0)  # Increased from (10.0, 15.0)

        # CRITICAL FIX: Disable joint reset randomization to use asset's init_state
        # This allows the carefully designed initial pose to be used
        self.domain_rand.events.reset_robot_joints.params["position_range"] = (
            0.0, 0.0)  # No randomization - use exact init_state
        self.domain_rand.events.reset_robot_joints.params["velocity_range"] = (
            0.0, 0.0)  # No initial velocity


@configclass
class RioluHumanoidV1LightFlatAgentCfg(BaseAgentCfg):
    experiment_name: str = "riolu_humanoid_v1_light_flat"
    wandb_project: str = "riolu_humanoid_v1_light_flat"

    def __post_init__(self):
        super().__post_init__()

        # Set initial learning rate and schedule
        self.algorithm.learning_rate = 5e-4  # Increased from 5e-4 for faster learning
        self.algorithm.entropy_coef = 0.01

        # Reduce initial action noise for more stable training
        self.policy.init_noise_std = 0.1  # Significantly reduced for more stable movement


@configclass
class RioluHumanoidV1LightRoughEnvCfg(RioluHumanoidV1LightFlatEnvCfg):

    def __post_init__(self):
        super().__post_init__()
        self.scene.height_scanner.enable_height_scan = True
        self.scene.terrain_generator = ROUGH_TERRAINS_CFG
        self.robot.actor_obs_history_length = 1
        self.robot.critic_obs_history_length = 1
        self.reward.feet_air_time.weight = 0.25
        #self.reward.track_lin_vel_xy_exp.weight = 1.5
        #self.reward.track_ang_vel_z_exp.weight = 1.5
        self.reward.lin_vel_z_l2.weight = -0.25


@configclass
class RioluHumanoidV1LightRoughAgentCfg(BaseAgentCfg):
    experiment_name: str = "riolu_humanoid_light_rough"
    wandb_project: str = "riolu_humanoid_light_rough"

    def __post_init__(self):
        super().__post_init__()
        self.policy.class_name = "ActorCriticRecurrent"
        self.policy.actor_hidden_dims = [256, 256, 128]
        self.policy.critic_hidden_dims = [256, 256, 128]
        self.policy.rnn_hidden_size = 256
        self.policy.rnn_num_layers = 1
        self.policy.rnn_type = "lstm"

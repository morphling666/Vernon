from legged_lab.envs.base.base_env_config import (BaseEnvCfg, BaseAgentCfg,
                                                  RewardCfg)
from legged_lab.terrains import GRAVEL_TERRAINS_CFG, ROUGH_TERRAINS_CFG
from isaaclab.managers import RewardTermCfg as RewTerm
import legged_lab.mdp as mdp
from isaaclab.managers.scene_entity_cfg import SceneEntityCfg
from isaaclab.utils import configclass
from legged_lab.assets.anybotics import RIOLU_HUMANOID_METAL_FOOT_CFG
from legged_lab.envs.base.base_config import CommandsCfg, CommandRangesCfg
import math


@configclass
class RioluHumanoidLightRewardCfg(RewardCfg):
    track_lin_vel_xy_exp = RewTerm(
        func=mdp.track_lin_vel_xy_yaw_frame_exp,
        weight=4.0,
        params={"std": 0.5})  # PRIMARY: Follow actual commanded directions
    #body_lin_vel_x_exp = RewTerm(func=mdp.body_lin_vel_x_exp, weight=3, params={"std": 0.5})  # DISABLED: Only rewards forward motion
    track_ang_vel_z_exp = RewTerm(func=mdp.track_ang_vel_z_world_exp,
                                  weight=1.5,
                                  params={"std": 0.5})
    lin_vel_z_l2 = RewTerm(func=mdp.lin_vel_z_l2, weight=-1.0)
    ang_vel_xy_l2 = RewTerm(func=mdp.ang_vel_xy_l2, weight=-0.05)
    energy = RewTerm(func=mdp.energy, weight=-5e-4)
    dof_acc_l2 = RewTerm(func=mdp.joint_acc_l2, weight=-5e-8)
    action_rate_l2 = RewTerm(
        func=mdp.action_rate_l2,
        weight=-0.003)  # REDUCED: Allow more dynamic stepping motions
    undesired_contacts = RewTerm(func=mdp.undesired_contacts,
                                 weight=-1.0,
                                 params={
                                     "sensor_cfg":
                                         SceneEntityCfg("contact_sensor",
                                                        body_names=".*base.*"),
                                     "threshold":
                                         1.0
                                 })
    fly = RewTerm(
        func=mdp.fly,
        weight=-0.5,
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=".*ankle.*"),
            "threshold":
                1.0
        })  # REDUCED: Allow brief double-support phases during stepping
    body_orientation_l2 = RewTerm(
        func=mdp.body_orientation_l2,
        params={"asset_cfg": SceneEntityCfg("robot", body_names=".*body.*")},
        weight=-4.0)  # Doubled to prevent forward lean
    flat_orientation_l2 = RewTerm(func=mdp.flat_orientation_l2,
                                  weight=-1.0)  # Increased to keep body upright
    termination_penalty = RewTerm(func=mdp.is_terminated, weight=-200.0)
    feet_air_time = RewTerm(func=mdp.feet_air_time_positive_biped,
                            weight=0.5,
                            params={
                                "sensor_cfg":
                                    SceneEntityCfg("contact_sensor",
                                                   body_names=".*ankle.*"),
                                "threshold":
                                    0.08
                            })  # INCREASED: Encourage foot lifting for stepping
    alternating_gait = RewTerm(func=mdp.alternating_gait_reward,
                               weight=1.0,
                               params={
                                   "sensor_cfg":
                                       SceneEntityCfg("contact_sensor",
                                                      body_names=".*ankle.*"),
                                   "min_contact_time":
                                       0.08
                               })  # INCREASED: Strong alternating step reward
    feet_slide = RewTerm(func=mdp.feet_slide,
                         weight=-0.02,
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
    feet_too_near = RewTerm(
        func=mdp.feet_too_near_humanoid,
        weight=-0.02,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle.*"]),
            "threshold": 0.08
        })  # REDUCED: Allow closer feet during stepping
    # step_frequency = RewTerm(func=mdp.step_frequency_reward, weight=0.3, params={"sensor_cfg": SceneEntityCfg("contact_sensor", body_names=".*ankle.*"), "target_freq": 1.5, "tolerance": 0.5})  # NEW: Would encourage human-like step frequency (function needs implementation)
    optimal_stance_width = RewTerm(
        func=mdp.optimal_stance_width,
        weight=0.2,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle.*"]),
            "optimal_width": 0.12,
            "tolerance": 0.04
        })  # ENABLED: Encourage human-like stance width during stepping
    feet_stumble = RewTerm(func=mdp.feet_stumble,
                           weight=-2.0,
                           params={
                               "sensor_cfg":
                                   SceneEntityCfg("contact_sensor",
                                                  body_names=[".*ankle.*"])
                           })
    dof_pos_limits = RewTerm(func=mdp.joint_pos_limits, weight=-2.0)
    joint_deviation_hip = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.02,
        params={
            "asset_cfg":
                SceneEntityCfg("robot", joint_names=[".*waist.*", ".*elbow.*"])
        })  # FURTHER REDUCED: Allow natural body movement during walking
    joint_deviation_arms = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.01,
        params={
            "asset_cfg":
                SceneEntityCfg("robot", joint_names=[".*shoulder.*", ".*arm.*"])
        })  # FURTHER REDUCED: Allow natural arm swing
    joint_deviation_legs = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.001,
        params={
            "asset_cfg":
                SceneEntityCfg("robot",
                               joint_names=[
                                   ".*hip.*", ".*knee.*", ".*ankle.*",
                                   ".*thigh.*"
                               ])
        })  # MINIMAL: Allow full range stepping motions


@configclass
class RioluHumanoidLightFlatEnvCfg(BaseEnvCfg):

    reward = RioluHumanoidLightRewardCfg()

    # Override commands to fix X-bias and reduce standing environments
    commands: CommandsCfg = CommandsCfg(
        resampling_time_range=(8.0, 12.0),  # Add some variety to resampling
        rel_standing_envs=0.02,  # Reduced from 0.2 to 0.02 (2% instead of 20%)
        rel_heading_envs=1.0,
        heading_command=True,
        heading_control_stiffness=0.5,
        debug_vis=True,
        ranges=CommandRangesCfg(
            lin_vel_x=(-1.0,
                       1.2),  # INCREASED: Encourage more dynamic forward motion
            lin_vel_y=(
                -0.4, 0.4
            ),  # REDUCED: Less lateral movement to focus on forward walking
            ang_vel_z=(
                -0.8,
                0.8),  # REDUCED: Less turning to focus on straight walking
            heading=(-math.pi, math.pi)),
    )

    def __post_init__(self):
        super().__post_init__()
        self.scene.height_scanner.prim_body_name = "base_link"
        self.scene.robot = RIOLU_HUMANOID_METAL_FOOT_CFG
        self.scene.terrain_type = "generator"
        self.scene.terrain_generator = GRAVEL_TERRAINS_CFG

        # Improved robot configuration
        self.robot.terminate_contacts_body_names = [".*base.*"]
        self.robot.feet_body_names = [".*ankle.*"]

        # Reduced domain randomization for more stable training
        self.domain_rand.events.add_base_mass.params["asset_cfg"].body_names = [
            ".*base.*"
        ]
        self.domain_rand.events.add_base_mass.params[
            "mass_distribution_params"] = (-0.1, 0.3
                                          )  # Reduced from (-0.2, 0.5)

        # Reduce reset randomization for more stable initial conditions
        self.domain_rand.events.reset_base.params["pose_range"]["x"] = (
            -0.2, 0.2)  # Reduced from (-0.5, 0.5)
        self.domain_rand.events.reset_base.params["pose_range"]["y"] = (
            -0.2, 0.2)  # Reduced from (-0.5, 0.5)
        self.domain_rand.events.reset_base.params["velocity_range"]["x"] = (
            -0.2, 0.2)  # Reduced from (-0.5, 0.5)
        self.domain_rand.events.reset_base.params["velocity_range"]["y"] = (
            -0.2, 0.2)  # Reduced from (-0.5, 0.5)
        self.domain_rand.events.reset_base.params["velocity_range"]["z"] = (
            -0.2, 0.2)  # Reduced from (-0.5, 0.5)

        # CRITICAL FIX: Disable joint reset randomization to use asset's init_state
        # This allows the carefully designed initial pose to be used
        self.domain_rand.events.reset_robot_joints.params["position_range"] = (
            1.0, 1.0)  # No randomization - use exact init_state
        self.domain_rand.events.reset_robot_joints.params["velocity_range"] = (
            0.0, 0.0)  # No initial velocity


@configclass
class RioluHumanoidLightFlatAgentCfg(BaseAgentCfg):
    experiment_name: str = "riolu_humanoid_light_flat"
    wandb_project: str = "riolu_humanoid_light_flat"

    def __post_init__(self):
        super().__post_init__()

        # Set initial learning rate and schedule
        self.algorithm.learning_rate = 4e-4


@configclass
class RioluHumanoidLightRoughEnvCfg(RioluHumanoidLightFlatEnvCfg):

    def __post_init__(self):
        super().__post_init__()
        self.scene.height_scanner.enable_height_scan = True
        self.scene.terrain_generator = ROUGH_TERRAINS_CFG
        self.robot.actor_obs_history_length = 1
        self.robot.critic_obs_history_length = 1
        self.reward.feet_air_time.weight = 0.25
        self.reward.track_lin_vel_xy_exp.weight = 1.5
        self.reward.track_ang_vel_z_exp.weight = 1.5
        self.reward.lin_vel_z_l2.weight = -0.25


@configclass
class RioluHumanoidLightRoughAgentCfg(BaseAgentCfg):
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

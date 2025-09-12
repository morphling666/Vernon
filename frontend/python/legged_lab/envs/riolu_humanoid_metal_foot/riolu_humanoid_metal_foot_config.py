from legged_lab.envs.base.base_env_config import (BaseEnvCfg, BaseAgentCfg,
                                                  RewardCfg)
from legged_lab.terrains import GRAVEL_TERRAINS_CFG, ROUGH_TERRAINS_CFG
from isaaclab.managers import RewardTermCfg as RewTerm
import legged_lab.mdp as mdp
from isaaclab.managers.scene_entity_cfg import SceneEntityCfg
from isaaclab.utils import configclass
from legged_lab.assets.anybotics import RIOLU_HUMANOID_METAL_FOOT_CFG


@configclass
class RioluHumanoidMetalFootRewardCfg(RewardCfg):
    # Primary locomotion rewards - increased weights for better learning signal
    track_lin_vel_xy_exp = RewTerm(func=mdp.track_lin_vel_xy_yaw_frame_exp,
                                   weight=3,
                                   params={"std": 0.5})  # Reduced weight
    #body_lin_vel_x_exp = RewTerm(func=mdp.body_lin_vel_x_exp, weight=1.0, params={"std": 0.5})  # NEW: Encourage forward motion in body frame
    track_ang_vel_z_exp = RewTerm(func=mdp.track_ang_vel_z_world_exp,
                                  weight=1.5,
                                  params={"std": 0.5})

    # Stability rewards - reduced penalties to allow more exploration
    lin_vel_z_l2 = RewTerm(func=mdp.lin_vel_z_l2,
                           weight=-0.5)  # Reduced from -1.0
    ang_vel_xy_l2 = RewTerm(func=mdp.ang_vel_xy_l2,
                            weight=-0.02)  # Reduced from -0.05

    # Energy efficiency - reduced penalty
    energy = RewTerm(func=mdp.energy, weight=-5e-4)  # Reduced from -1e-3

    # Smoothness rewards - increased penalties to prevent action explosion
    dof_acc_l2 = RewTerm(func=mdp.joint_acc_l2,
                         weight=-1e-7)  # Reduced from -2.5e-7
    action_rate_l2 = RewTerm(
        func=mdp.action_rate_l2,
        weight=-0.02)  # Increased from -0.005 to prevent action rate explosion

    # Contact rewards - adjusted for better stability
    undesired_contacts = RewTerm(func=mdp.undesired_contacts,
                                 weight=-0.5,
                                 params={
                                     "sensor_cfg":
                                         SceneEntityCfg(
                                             "contact_sensor",
                                             body_names="(?!.*ankle.*).*"),
                                     "threshold":
                                         1.0
                                 })  # Reduced from -1.0
    fly = RewTerm(func=mdp.fly,
                  weight=-0.5,
                  params={
                      "sensor_cfg":
                          SceneEntityCfg("contact_sensor",
                                         body_names=".*ankle.*"),
                      "threshold":
                          1.0
                  })  # Reduced from -1.0

    # Orientation rewards - reduced penalties
    body_orientation_l2 = RewTerm(
        func=mdp.body_orientation_l2,
        params={"asset_cfg": SceneEntityCfg("robot", body_names=".*base.*")},
        weight=-1.0)  # Reduced from -2.0
    flat_orientation_l2 = RewTerm(func=mdp.flat_orientation_l2,
                                  weight=-0.5)  # Reduced from -1.0

    # Termination penalty - reduced to allow more learning
    termination_penalty = RewTerm(func=mdp.is_terminated,
                                  weight=-100.0)  # Reduced from -200.0

    # Walking gait rewards - increased for better locomotion
    feet_air_time = RewTerm(func=mdp.feet_air_time_positive_biped,
                            weight=0.3,
                            params={
                                "sensor_cfg":
                                    SceneEntityCfg("contact_sensor",
                                                   body_names=".*ankle.*"),
                                "threshold":
                                    0.4
                            })  # Increased from 0.15
    feet_slide = RewTerm(func=mdp.feet_slide,
                         weight=-0.1,
                         params={
                             "sensor_cfg":
                                 SceneEntityCfg("contact_sensor",
                                                body_names=".*ankle.*"),
                             "asset_cfg":
                                 SceneEntityCfg("robot", body_names=".*ankle.*")
                         })  # Reduced from -0.25
    feet_force = RewTerm(func=mdp.body_force,
                         weight=-1e-3,
                         params={
                             "sensor_cfg":
                                 SceneEntityCfg("contact_sensor",
                                                body_names=".*ankle.*"),
                             "threshold":
                                 500,
                             "max_reward":
                                 400
                         })  # Reduced from -3e-3

    # Collision avoidance - adjusted for natural stance width
    feet_too_near = RewTerm(
        func=mdp.feet_too_near_humanoid,
        weight=-0.2,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle.*"]),
            "threshold": 0.1
        })  # Much smaller penalty and threshold for natural stance
    feet_stumble = RewTerm(func=mdp.feet_stumble,
                           weight=-1.0,
                           params={
                               "sensor_cfg":
                                   SceneEntityCfg("contact_sensor",
                                                  body_names=[".*ankle.*"])
                           })  # Reduced from -2.0

    # Joint limits - reduced penalty
    dof_pos_limits = RewTerm(func=mdp.joint_pos_limits,
                             weight=-1.0)  # Reduced from -2.0

    # Joint deviation rewards - adjusted for proper stance
    joint_deviation_hip = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.1,
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=[".*elbow.*"])
        })  # Reduced from -0.15
    joint_deviation_arms = RewTerm(func=mdp.joint_deviation_l1,
                                   weight=-0.3,
                                   params={
                                       "asset_cfg":
                                           SceneEntityCfg("robot",
                                                          joint_names=[
                                                              ".*waist.*",
                                                              ".*shoulder.*",
                                                              ".*arm.*"
                                                          ])
                                   })  # Reduced from -0.5, removed neck
    joint_deviation_legs = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.05,
        params={
            "asset_cfg":
                SceneEntityCfg("robot",
                               joint_names=[
                                   ".*hip.*", ".*knee.*", ".*ankle.*",
                                   ".*thigh.*"
                               ])
        })  # Increased to encourage proper leg positioning


@configclass
class RioluHumanoidMetalFootFlatEnvCfg(BaseEnvCfg):

    reward = RioluHumanoidMetalFootRewardCfg()

    def __post_init__(self):
        super().__post_init__()
        self.scene.height_scanner.prim_body_name = "base_link"
        self.scene.robot = RIOLU_HUMANOID_METAL_FOOT_CFG
        self.scene.terrain_type = "generator"
        self.scene.terrain_generator = GRAVEL_TERRAINS_CFG

        # Improved robot configuration
        self.robot.terminate_contacts_body_names = [".*base.*", ".*body.*"]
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
class RioluHumanoidMetalFootFlatAgentCfg(BaseAgentCfg):
    experiment_name: str = "riolu_humanoid_metal_foot_flat"
    wandb_project: str = "riolu_humanoid_metal_foot_flat"

    def __post_init__(self):
        super().__post_init__()

        # Set initial learning rate and schedule
        self.algorithm.learning_rate = 5e-4
        self.algorithm.schedule = "adaptive"
        self.algorithm.entropy_coef = 0.01  # Increased from 0.005 for more exploration
        self.algorithm.desired_kl = 0.015  # Increased from 0.01 for more conservative updates
        self.policy.init_noise_std = 0.3  # Further reduced to prevent action explosion


@configclass
class RioluHumanoidMetalFootRoughEnvCfg(RioluHumanoidMetalFootFlatEnvCfg):

    def __post_init__(self):
        super().__post_init__()
        self.scene.height_scanner.enable_height_scan = True
        self.scene.terrain_generator = ROUGH_TERRAINS_CFG
        self.robot.actor_obs_history_length = 1
        self.robot.critic_obs_history_length = 1
        self.reward.feet_air_time.weight = 0.4  # Increased from 0.25
        self.reward.track_lin_vel_xy_exp.weight = 2.5  # Increased from 1.5
        self.reward.track_ang_vel_z_exp.weight = 2.0  # Increased from 1.5
        self.reward.lin_vel_z_l2.weight = -0.3  # Reduced from -0.25


@configclass
class RioluHumanoidMetalFootRoughAgentCfg(BaseAgentCfg):
    experiment_name: str = "riolu_humanoid_metal_foot_rough_improved"
    wandb_project: str = "riolu_humanoid_metal_foot_rough_improved"

    def __post_init__(self):
        super().__post_init__()
        self.policy.class_name = "ActorCriticRecurrent"
        self.policy.actor_hidden_dims = [256, 256, 128]
        self.policy.critic_hidden_dims = [256, 256, 128]
        self.policy.rnn_hidden_size = 256
        self.policy.rnn_num_layers = 1
        self.policy.rnn_type = "lstm"

        # Improved learning parameters for rough terrain
        self.algorithm.learning_rate = 3e-4  # Further reduced for rough terrain
        self.algorithm.entropy_coef = 0.015  # Increased exploration
        self.algorithm.desired_kl = 0.02  # More conservative updates
        self.policy.init_noise_std = 0.3  # Reduced initial noise

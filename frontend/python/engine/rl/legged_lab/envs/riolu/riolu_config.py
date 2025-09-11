from legged_lab.envs.base.base_env_config import (BaseEnvCfg, BaseAgentCfg,
                                                  RewardCfg)
from legged_lab.terrains import GRAVEL_TERRAINS_CFG, ROUGH_TERRAINS_CFG
from isaaclab.managers import RewardTermCfg as RewTerm
import legged_lab.mdp as mdp
from isaaclab.managers.scene_entity_cfg import SceneEntityCfg
from isaaclab.utils import configclass
from legged_lab.assets.anybotics import RIOLU_CFG


@configclass
class RioluRewardCfg(RewardCfg):
    track_lin_vel_xy_exp = RewTerm(func=mdp.track_lin_vel_xy_yaw_frame_exp,
                                   weight=1.0,
                                   params={"std": 0.5})
    track_ang_vel_z_exp = RewTerm(func=mdp.track_ang_vel_z_world_exp,
                                  weight=1.0,
                                  params={"std": 0.5})
    lin_vel_z_l2 = RewTerm(func=mdp.lin_vel_z_l2, weight=-1.0)
    ang_vel_xy_l2 = RewTerm(func=mdp.ang_vel_xy_l2, weight=-0.05)
    energy = RewTerm(func=mdp.energy, weight=-1e-3)
    dof_acc_l2 = RewTerm(func=mdp.joint_acc_l2, weight=-1.25e-7)
    action_rate_l2 = RewTerm(func=mdp.action_rate_l2, weight=-0.01)
    undesired_contacts = RewTerm(
        func=mdp.undesired_contacts,
        weight=-1.0,
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names="(?!.*ankle.*).*"),
            "threshold":
                1.0
        },
    )
    fly = RewTerm(
        func=mdp.fly,
        weight=-1.0,
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=".*ankle.*"),
            "threshold":
                1.0
        },
    )
    flat_orientation_l2 = RewTerm(func=mdp.flat_orientation_l2, weight=-1.0)
    termination_penalty = RewTerm(func=mdp.is_terminated, weight=-200.0)
    feet_air_time = RewTerm(
        func=mdp.feet_air_time_positive_biped,
        weight=0.5,
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=".*ankle.*"),
            "threshold":
                0.4
        },
    )
    feet_slide = RewTerm(
        func=mdp.feet_slide,
        weight=-0.25,
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=".*ankle.*"),
            "asset_cfg":
                SceneEntityCfg("robot", body_names=".*ankle.*"),
        },
    )
    feet_force = RewTerm(
        func=mdp.body_force,
        weight=-3e-3,
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=".*ankle.*"),
            "threshold":
                400,
            "max_reward":
                400
        },
    )
    feet_stumble = RewTerm(
        func=mdp.feet_stumble,
        weight=-2.0,
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=".*ankle.*")
        },
    )
    dof_pos_limits = RewTerm(func=mdp.joint_pos_limits, weight=-2.0)


@configclass
class RioluFlatEnvCfg(BaseEnvCfg):

    reward = RioluRewardCfg()

    def __post_init__(self):
        super().__post_init__()
        self.scene.height_scanner.prim_body_name = "base_link"
        self.scene.robot = RIOLU_CFG
        self.scene.terrain_type = "generator"
        self.scene.terrain_generator = GRAVEL_TERRAINS_CFG
        self.robot.terminate_contacts_body_names = [".*base.*", ".*head.*"]
        self.robot.feet_body_names = [".*ankle.*"]
        self.domain_rand.events.add_base_mass.params["asset_cfg"].body_names = [
            ".*base.*"
        ]


@configclass
class RioluFlatAgentCfg(BaseAgentCfg):
    experiment_name: str = "riolu_flat"
    wandb_project: str = "riolu_flat"


@configclass
class RioluRoughEnvCfg(RioluFlatEnvCfg):

    def __post_init__(self):
        super().__post_init__()
        self.scene.height_scanner.enable_height_scan = True
        self.scene.terrain_generator = ROUGH_TERRAINS_CFG
        self.robot.actor_obs_history_length = 1
        self.robot.critic_obs_history_length = 1
        self.reward.track_lin_vel_xy_exp.weight = 1.5
        self.reward.track_ang_vel_z_exp.weight = 1.5
        self.reward.lin_vel_z_l2.weight = -0.25


@configclass
class RioluRoughAgentCfg(BaseAgentCfg):
    experiment_name: str = "riolu_rough"
    wandb_project: str = "riolu_rough"

    def __post_init__(self):
        super().__post_init__()
        self.policy.class_name = "ActorCriticRecurrent"
        self.policy.actor_hidden_dims = [256, 256, 128]
        self.policy.critic_hidden_dims = [256, 256, 128]
        self.policy.rnn_hidden_size = 256
        self.policy.rnn_num_layers = 1
        self.policy.rnn_type = "lstm"
        self.policy.critic_lr = 5e-4
        self.policy.clip_value_loss = True

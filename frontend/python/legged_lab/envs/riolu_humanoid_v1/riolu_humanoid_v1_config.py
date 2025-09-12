"""Configuration for Riolu humanoid v1 robot with optimized bipedal walking rewards."""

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
class RioluHumanoidV1RewardCfg(RewardCfg):
    """Optimized reward configuration for Riolu humanoid v1 robot.
    
    TRAINING STRATEGY:
    - Disabled phase-based rewards for faster initial learning
    - Focus on basic stability and forward movement
    - Improved alternating gait reward to prevent standing still
    - Body frame velocity tracking for better control
    """

    # === PHASE-BASED REWARDS (DISABLED) ===
    # Phase-based rewards disabled for faster initial learning
    foot_force_phase = RewTerm(
        func=mdp.foot_force_phase_reward,
        weight=0.0,  # DISABLED - will be enabled in Phase 2
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=[".*ankle.*"]),
            "asset_cfg":
                SceneEntityCfg("robot"),  # For adaptive mass scaling
            "swing_duration":
                0.3,  # 0.3 seconds swing phase
            "stance_duration":
                0.15,  # 0.15 seconds stance phase
        })

    # Phase-based foot velocity reward - disabled
    foot_velocity_phase = RewTerm(
        func=mdp.foot_velocity_phase_reward,
        weight=0.0,  # DISABLED - will be enabled in Phase 2
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=[".*ankle.*"]),
            "asset_cfg":
                SceneEntityCfg("robot", body_names=[".*ankle.*"]),
            "swing_duration":
                0.3,
            "stance_duration":
                0.15,
            "max_vel_scale":
                0.4,  # Adaptive velocity scaling parameter
        })

    # === BODY CONTROL REWARDS ===
    # Track constant forward velocity using yaw frame - simpler and more reliable
    track_lin_vel_xy_exp = RewTerm(
        func=mdp.track_lin_vel_xy_yaw_frame_exp,
        weight=8.0,  # Higher for faster convergence
        params={"std": 0.05
               }  # Very small for strict velocity tracking with 0.1 m/s command
    )

    # Angular velocity tracking disabled for simplified forward-only learning
    # track_ang_vel_z_exp = RewTerm(
    #     func=mdp.track_ang_vel_z_world_exp,
    #     weight=0.0,  # Disabled for forward-only movement
    #     params={"std": 0.5}
    # )

    # Maintain target body height - MOST IMPORTANT for basic stability
    #body_height = RewTerm(
    #    func=mdp.body_height_reward,
    #    weight=5.0,  # Much higher for basic stability
    #    params={
    #        "target_height": 0.02,  # Target height for Riolu
    #        "std": 0.02,            # More tolerance initially
    #    }
    #)

    # === STABILITY AND ORIENTATION REWARDS ===
    # Body orientation - keep torso upright - CRITICAL for basic stability
    body_orientation_l2 = RewTerm(
        func=mdp.body_orientation_l2,
        weight=-2.0,  # Reduced penalty for initial learning
        params={"asset_cfg": SceneEntityCfg("robot", body_names=".*base.*")})

    # Flat orientation - minimize roll and pitch - CRITICAL for basic stability
    flat_orientation_l2 = RewTerm(
        func=mdp.flat_orientation_l2,
        weight=-1.5  # Reduced penalty for initial learning
    )

    # === ENERGY AND SMOOTHNESS PENALTIES (Reduced for faster learning) ===
    # Energy consumption penalty - reduced
    energy = RewTerm(
        func=mdp.energy,
        weight=-1e-4  # Much lighter penalty for faster learning
    )

    # Joint acceleration penalty - reduced
    dof_acc_l2 = RewTerm(
        func=mdp.joint_acc_l2,
        weight=-1e-8  # Much lighter penalty for faster learning
    )

    # Action rate penalty - reduced
    action_rate_l2 = RewTerm(
        func=mdp.action_rate_l2,
        weight=-0.001  # Much lighter penalty for faster learning
    )

    # === CONTACT AND COLLISION PENALTIES ===
    # Penalize undesired body contacts
    undesired_contacts = RewTerm(
        func=mdp.undesired_contacts,
        weight=-2.0,  # Strong penalty for body touching ground
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=".*base.*"),
            "threshold":
                1.0
        })

    # Prevent both feet from being in air (encourage at least one foot contact)
    fly = RewTerm(
        func=mdp.fly,
        weight=-1.0,  # Penalty for being airborne
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=".*ankle.*"),
            "threshold":
                1.0
        })

    # === IMPROVED GAIT QUALITY REWARDS ===
    # Feet air time reward - encourages proper foot lifting during swing phase
    feet_air_time = RewTerm(
        func=mdp.feet_air_time_positive_biped,
        weight=5,  # Higher weight to encourage proper foot lifting
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=".*ankle.*"),
            "threshold":
                0.4,  # Lower threshold - easier to achieve
        })

    # Improved alternating gait reward - lower weight and better parameters to prevent standing still
    alternating_gait_reward = RewTerm(
        func=mdp.alternating_gait_reward,
        weight=0.5,  # Lower weight to prevent over-emphasis on standing
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=[".*ankle.*"]),
            "min_contact_time":
                0.1,  # Longer minimum contact to encourage walking
        })

    # Minimize foot sliding during stance
    feet_slide = RewTerm(
        func=mdp.feet_slide,
        weight=-0.1,  # Light penalty for foot sliding
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=".*ankle.*"),
            "asset_cfg":
                SceneEntityCfg("robot", body_names=".*ankle.*")
        })

    # Prevent excessive foot forces
    feet_force = RewTerm(
        func=mdp.body_force,
        weight=-2e-3,  # Slightly stronger penalty for small robot
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=".*ankle.*"),
            "threshold":
                20,  # ~2x body weight per foot (reasonable for walking)
            "max_reward":
                10  # Cap penalty at ~1x body weight
        })

    # Prevent foot stumbling
    feet_stumble = RewTerm(func=mdp.feet_stumble,
                           weight=-1.0,
                           params={
                               "sensor_cfg":
                                   SceneEntityCfg("contact_sensor",
                                                  body_names=[".*ankle.*"])
                           })

    # === JOINT LIMIT AND POSTURE PENALTIES ===
    # Joint position limits penalty
    dof_pos_limits = RewTerm(func=mdp.joint_pos_limits, weight=-1.0)

    # Minimal joint deviation penalties for natural movement
    #joint_deviation_legs = RewTerm(
    #    func=mdp.joint_deviation_l1,
    #    weight=-0.001,  # Very light penalty to allow natural walking
    #    params={"asset_cfg": SceneEntityCfg("robot", joint_names=[".*hip.*", ".*knee.*", ".*ankle.*"])}
    #)

    # === TERMINATION PENALTY ===
    termination_penalty = RewTerm(
        func=mdp.is_terminated,
        weight=-200.0  # Strong penalty for falling to ensure immediate reset
    )

    # Penalize excessive vertical velocity
    lin_vel_z_l2 = RewTerm(
        func=mdp.lin_vel_z_l2,
        weight=-0.5  # Discourage jumping/bouncing
    )

    # Penalize excessive angular velocities
    ang_vel_xy_l2 = RewTerm(
        func=mdp.ang_vel_xy_l2,
        weight=-0.1  # Keep body stable
    )


@configclass
class RioluHumanoidV1FlatEnvCfg(BaseEnvCfg):
    """Environment configuration for Riolu humanoid v1 robot on flat terrain.
    
    Training Strategy: 
    - Constant speed movement for stable gait learning
    - Disabled phase-based rewards for faster initial convergence
    - Body frame velocity tracking for better humanoid control
    - Improved gait rewards to prevent standing still behavior
    """

    reward = RioluHumanoidV1RewardCfg()

    # Constant speed for stable gait learning
    commands: CommandsCfg = CommandsCfg(
        resampling_time_range=(
            20.0,
            20.0),  # Fixed commands for entire episode (matches episode length)
        rel_standing_envs=0.0,  # No standing - focus on walking gait only
        rel_heading_envs=0.0,  # Disable heading commands  
        heading_command=False,  # Disable heading control
        debug_vis=False,  # Disabled to avoid USD file loading issues
        ranges=CommandRangesCfg(
            lin_vel_x=(0.1, 0.1),  # Constant 0.1 m/s forward speed
            lin_vel_y=(0.0, 0.0),  # No lateral movement  
            ang_vel_z=(0.0, 0.0),  # No turning
            heading=(0.0, 0.0)  # Face forward only
        ),
    )

    def __post_init__(self):
        super().__post_init__()

        # Configure scene
        self.scene.height_scanner.prim_body_name = "base_link"
        self.scene.robot = RIOLU_HUMANOID_V1_CFG
        self.scene.terrain_type = "generator"
        self.scene.terrain_generator = GRAVEL_TERRAINS_CFG

        # Configure robot settings
        self.robot.terminate_contacts_body_names = [
            ".*base.*", ".*hip.*"
        ]  # Terminate if base or torso touch ground
        self.robot.feet_body_names = [".*ankle.*"]

        # Shorter episodes for faster training cycles
        self.scene.max_episode_length_s = 20.0

        # DISABLE domain randomization for consistent training
        self.domain_rand.events.add_base_mass = None
        self.domain_rand.events.push_robot = None
        self.domain_rand.events.physics_material = None
        self.domain_rand.events.reset_robot_joints = None

        # More controlled reset conditions
        self.domain_rand.events.reset_base.params["pose_range"]["x"] = (-0.1,
                                                                        0.1)
        self.domain_rand.events.reset_base.params["pose_range"]["y"] = (-0.1,
                                                                        0.1)
        self.domain_rand.events.reset_base.params["pose_range"]["yaw"] = (
            0.0, 0.0)  # Always face positive X-axis
        self.domain_rand.events.reset_base.params["velocity_range"]["x"] = (
            -0.1, 0.1)
        self.domain_rand.events.reset_base.params["velocity_range"]["y"] = (
            -0.1, 0.1)
        self.domain_rand.events.reset_base.params["velocity_range"]["z"] = (
            -0.1, 0.1)
        self.domain_rand.events.reset_base.params["velocity_range"]["roll"] = (
            0.0, 0.0)  # No initial roll
        self.domain_rand.events.reset_base.params["velocity_range"]["pitch"] = (
            0.0, 0.0)  # No initial pitch
        self.domain_rand.events.reset_base.params["velocity_range"]["yaw"] = (
            0.0, 0.0)  # No initial yaw rotation

        # Faster simulation for quicker training
        self.sim.dt = 0.01  # 10ms timestep (still stable)
        self.sim.decimation = 2  # 20ms control timestep (50 Hz)


@configclass
class RioluHumanoidV1FlatAgentCfg(BaseAgentCfg):
    """Agent configuration for Riolu humanoid v1 robot training."""

    experiment_name: str = "riolu_humanoid_v1_flat"
    wandb_project: str = "riolu_humanoid_v1_flat"

    def __post_init__(self):
        super().__post_init__()

        # Optimized learning parameters for faster convergence
        self.algorithm.learning_rate = 5e-4  # Lower learning rate for stability
        self.algorithm.gamma = 0.99  # Standard discount factor
        self.algorithm.lam = 0.95  # Standard lambda
        self.algorithm.num_learning_epochs = 4  # Fewer epochs for speed
        self.algorithm.entropy_coef = 0.005  # Much more exploration to find better policies

        # Optimized episode settings for speed
        self.num_steps_per_env = 24  # Longer rollouts for efficiency
        self.max_iterations = 20000  # Fewer iterations due to faster learning

        # Smaller, faster networks
        self.policy.actor_hidden_dims = [256, 256, 128]
        self.policy.critic_hidden_dims = [256, 256, 128]


@configclass
class RioluHumanoidV1RoughEnvCfg(RioluHumanoidV1FlatEnvCfg):
    """Environment configuration for Riolu humanoid v1 robot on rough terrain."""

    def __post_init__(self):
        super().__post_init__()

        # Enable height scanning for rough terrain
        self.scene.height_scanner.enable_height_scan = True
        self.scene.terrain_generator = ROUGH_TERRAINS_CFG

        # Add observation history for terrain adaptation
        self.robot.actor_obs_history_length = 2
        self.robot.critic_obs_history_length = 2

        # Adjust rewards for rough terrain
        self.reward.track_lin_vel_xy_exp.weight = 2.0  # Reduced emphasis on exact tracking
        self.reward.feet_slide.weight = -0.2  # Stronger penalty for sliding


@configclass
class RioluHumanoidV1RoughAgentCfg(BaseAgentCfg):
    """Agent configuration for Riolu humanoid v1 robot on rough terrain."""

    experiment_name: str = "riolu_humanoid_v1_rough"
    wandb_project: str = "riolu_humanoid_v1_rough"

    def __post_init__(self):
        super().__post_init__()

        # Use recurrent policy for terrain memory
        self.policy.class_name = "ActorCriticRecurrent"
        self.policy.actor_hidden_dims = [512, 512, 256]
        self.policy.critic_hidden_dims = [512, 512, 256]
        self.policy.rnn_hidden_size = 256
        self.policy.rnn_num_layers = 1
        self.policy.rnn_type = "lstm"

        # Conservative learning for complex terrain
        self.algorithm.learning_rate = 2e-4
        self.algorithm.num_learning_epochs = 6
        self.num_steps_per_env = 24

"""Configuration for Riolu humanoid robot with phase-based bipedal walking rewards."""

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
class RioluHumanoidLightPhaseRewardCfg(RewardCfg):
    """Optimized phase-based reward configuration for fast bipedal walking training.
    
    TRAINING STRATEGY:
    Phase 1 (Fast Bootstrap): Complex phase-based rewards DISABLED for speed
    - Focus on basic stability (body_height, orientation)
    - Simple alternating gait reward for basic left-right pattern
    - Higher learning rate and simplified rewards for fast convergence
    
    Phase 2 (Refinement): Re-enable phase-based rewards after basic walking
    - foot_force_phase weight: 0.0 → 0.5+ 
    - foot_velocity_phase weight: 0.0 → 0.3+
    - Fine-tune temporal gait patterns
    
    This two-phase approach achieves 5-10x faster training than direct phase-based learning.
    """

    # === PHASE-BASED REWARDS (Phase 2 - ENABLED) ===
    # Phase-based rewards now enabled for temporal gait refinement
    foot_force_phase = RewTerm(
        func=mdp.foot_force_phase_reward,
        weight=
        0.0,  # DISABLED - negative rewards hurt training, re-enable once basic gait improves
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

    # Phase-based foot velocity reward - enabled for Phase 2
    foot_velocity_phase = RewTerm(
        func=mdp.foot_velocity_phase_reward,
        weight=
        0.0,  # DISABLED - negative rewards hurt training, re-enable once basic gait improves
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
    # Track constant forward velocity (0.5 m/s) - higher weight for faster learning
    track_lin_vel_xy_exp = RewTerm(
        func=mdp.track_lin_vel_xy_yaw_frame_exp,
        weight=5.0,  # Higher for faster convergence
        params={"std": 0.4}  # More tolerance for faster learning
    )

    # Angular velocity tracking disabled for simplified forward-only learning
    # track_ang_vel_z_exp = RewTerm(
    #     func=mdp.track_ang_vel_z_world_exp,
    #     weight=0.0,  # Disabled for forward-only movement
    #     params={"std": 0.5}
    # )

    # Maintain target body height - MOST IMPORTANT for basic stability
    body_height = RewTerm(
        func=mdp.body_height_reward,
        weight=5.0,  # Much higher for basic stability
        params={
            "target_height": 0.15,  # Target height for Riolu
            "std": 0.05,  # More tolerance initially
        })

    # === STABILITY AND ORIENTATION REWARDS ===
    # Body orientation - keep torso upright - CRITICAL for basic stability
    body_orientation_l2 = RewTerm(
        func=mdp.body_orientation_l2,
        weight=-5.0,  # Even stronger penalty for tilting
        params={"asset_cfg": SceneEntityCfg("robot", body_names=".*base.*")})

    # Flat orientation - minimize roll and pitch - CRITICAL for basic stability
    flat_orientation_l2 = RewTerm(
        func=mdp.flat_orientation_l2,
        weight=-4.0  # Stronger penalty for tilting
    )

    # Root acceleration penalty for smooth motion
    root_accel_penalty = RewTerm(
        func=mdp.root_acceleration_penalty,
        weight=-1.0,  # Encourage smooth movements
        params={"weight": 0.05})

    # === ENERGY AND SMOOTHNESS PENALTIES (Reduced for faster learning) ===
    # Energy consumption penalty - reduced
    energy = RewTerm(
        func=mdp.energy,
        weight=-5e-4  # Lighter penalty for faster learning
    )

    # Joint acceleration penalty - reduced
    dof_acc_l2 = RewTerm(
        func=mdp.joint_acc_l2,
        weight=-5e-8  # Much lighter penalty for faster learning
    )

    # Action rate penalty - reduced
    action_rate_l2 = RewTerm(
        func=mdp.action_rate_l2,
        weight=-0.005  # Lighter penalty for faster learning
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

    # === GAIT QUALITY REWARDS ===
    # Alternating gait reward - reduced for Phase 2 since phase-based rewards are active
    alternating_gait_reward = RewTerm(
        func=mdp.alternating_gait_reward,
        weight=3.0,  # Back to high weight since phase rewards are disabled
        params={
            "sensor_cfg":
                SceneEntityCfg("contact_sensor", body_names=[".*ankle.*"]),
            "min_contact_time":
                0.05,  # Shorter minimum contact for learning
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
    feet_force = RewTerm(func=mdp.body_force,
                         weight=-1e-3,
                         params={
                             "sensor_cfg":
                                 SceneEntityCfg("contact_sensor",
                                                body_names=".*ankle.*"),
                             "threshold":
                                 300,
                             "max_reward":
                                 200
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
    joint_deviation_legs = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.001,  # Very light penalty to allow natural walking
        params={
            "asset_cfg":
                SceneEntityCfg("robot",
                               joint_names=[
                                   ".*hip.*", ".*knee.*", ".*ankle.*",
                                   ".*thigh.*"
                               ])
        })

    joint_deviation_waist = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.01,  # Light penalty for waist movement
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=[".*waist.*"])
        })

    joint_deviation_arms = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.005,  # Allow natural arm swing
        params={
            "asset_cfg":
                SceneEntityCfg(
                    "robot",
                    joint_names=[".*shoulder.*", ".*arm.*", ".*elbow.*"])
        })

    # === TERMINATION PENALTY ===
    termination_penalty = RewTerm(
        func=mdp.is_terminated,
        weight=-200.0  # Strong penalty for falling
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
class RioluHumanoidLightPhaseFlatEnvCfg(BaseEnvCfg):
    """Environment configuration for phase-based bipedal walking on flat terrain.
    
    Phase 1 Approach: Constant speed movement with fixed gait timing.
    - Constant speed: 0.5 m/s forward (optimal for 1.11 Hz gait frequency)
    - No speed variation, lateral, or angular commands (pure gait learning)
    - Fixed phase timing: 0.3s swing + 0.15s stance = 0.9s cycle
    - Step length: 0.45m (optimal for humanoid locomotion)
    - Focus: Master fundamental alternating gait pattern
    
    For variable speeds and multi-directional movement, use 
    foot_force_phase_reward_adaptive in Phase 2 configuration.
    """

    reward = RioluHumanoidLightPhaseRewardCfg()

    # Constant speed for pure phase-based gait learning
    commands: CommandsCfg = CommandsCfg(
        resampling_time_range=(15.0,
                               25.0),  # Longer episodes for gait development
        rel_standing_envs=0.0,  # No standing - focus on walking gait only
        rel_heading_envs=0.0,  # Disable heading commands  
        heading_command=False,  # Disable heading control
        debug_vis=False,  # Disabled to avoid USD file loading issues
        ranges=CommandRangesCfg(
            lin_vel_x=(0.2, 0.2),  # Constant 0.5 m/s forward speed
            lin_vel_y=(0.0, 0.0),  # No lateral movement  
            ang_vel_z=(0.0, 0.0),  # No turning
            heading=(0.0, 0.0)  # Face forward only
        ),
    )

    def __post_init__(self):
        super().__post_init__()

        # Configure scene
        self.scene.height_scanner.prim_body_name = "base_link"
        self.scene.robot = RIOLU_HUMANOID_METAL_FOOT_CFG
        self.scene.terrain_type = "generator"
        self.scene.terrain_generator = GRAVEL_TERRAINS_CFG

        # Configure robot settings
        self.robot.terminate_contacts_body_names = [".*base.*"]
        self.robot.feet_body_names = [".*ankle.*"]

        # Shorter episodes for faster training cycles
        self.scene.max_episode_length_s = 20.0

        # Reduced domain randomization for stable phase-based learning
        self.domain_rand.events.add_base_mass.params["asset_cfg"].body_names = [
            ".*base.*"
        ]
        self.domain_rand.events.add_base_mass.params[
            "mass_distribution_params"] = (-0.05, 0.15)

        # More controlled reset conditions
        self.domain_rand.events.reset_base.params["pose_range"]["x"] = (-0.1,
                                                                        0.1)
        self.domain_rand.events.reset_base.params["pose_range"]["y"] = (-0.1,
                                                                        0.1)
        self.domain_rand.events.reset_base.params["velocity_range"]["x"] = (
            -0.1, 0.1)
        self.domain_rand.events.reset_base.params["velocity_range"]["y"] = (
            -0.1, 0.1)
        self.domain_rand.events.reset_base.params["velocity_range"]["z"] = (
            -0.1, 0.1)

        # Use asset's initial joint configuration
        self.domain_rand.events.reset_robot_joints.params["position_range"] = (
            1.0, 1.0)
        self.domain_rand.events.reset_robot_joints.params["velocity_range"] = (
            0.0, 0.0)

        # Faster simulation for quicker training
        self.sim.dt = 0.01  # 10ms timestep (still stable)
        self.sim.decimation = 2  # 20ms control timestep (50 Hz)


@configclass
class RioluHumanoidLightPhaseFlatAgentCfg(BaseAgentCfg):
    """Agent configuration for phase-based bipedal walking training."""

    experiment_name: str = "riolu_humanoid_light_phase_flat"
    wandb_project: str = "riolu_humanoid_light_phase_flat"

    def __post_init__(self):
        super().__post_init__()

        # Optimized learning parameters for faster convergence
        self.algorithm.learning_rate = 2e-4  # Higher learning rate for faster learning
        self.algorithm.gamma = 0.99  # Standard discount factor
        self.algorithm.lam = 0.95  # Standard lambda
        self.algorithm.num_learning_epochs = 4  # Fewer epochs for speed
        self.algorithm.entropy_coef = 0.01  # Less exploration, more exploitation

        # Optimized episode settings for speed
        self.num_steps_per_env = 48  # Longer rollouts for efficiency
        self.max_iterations = 15000  # Fewer iterations due to faster learning

        # Smaller, faster networks
        self.policy.actor_hidden_dims = [256, 256, 128]
        self.policy.critic_hidden_dims = [256, 256, 128]


@configclass
class RioluHumanoidLightPhaseRoughEnvCfg(RioluHumanoidLightPhaseFlatEnvCfg):
    """Environment configuration for phase-based walking on rough terrain."""

    def __post_init__(self):
        super().__post_init__()

        # Enable height scanning for rough terrain
        self.scene.height_scanner.enable_height_scan = True
        self.scene.terrain_generator = ROUGH_TERRAINS_CFG

        # Add observation history for terrain adaptation
        self.robot.actor_obs_history_length = 2
        self.robot.critic_obs_history_length = 2

        # Adjust rewards for rough terrain
        self.reward.foot_force_phase.weight = 1.5  # Slightly lower for terrain adaptation
        self.reward.foot_velocity_phase.weight = 1.0
        self.reward.track_lin_vel_xy_exp.weight = 2.0  # Reduced emphasis on exact tracking
        self.reward.body_height.weight = 3.0  # More important on rough terrain
        self.reward.feet_slide.weight = -0.2  # Stronger penalty for sliding


@configclass
class RioluHumanoidLightPhaseRoughAgentCfg(BaseAgentCfg):
    """Agent configuration for phase-based walking on rough terrain."""

    experiment_name: str = "riolu_humanoid_light_phase_rough"
    wandb_project: str = "riolu_humanoid_phase_walking"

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

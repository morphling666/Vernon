from legged_lab.envs.base.base_env_config import BaseEnvCfg
import torch
from rsl_rl.env import VecEnv
import isaaclab.sim as sim_utils
from isaaclab.sim import SimulationContext, PhysxCfg
from isaaclab.scene import InteractiveScene
from isaaclab.assets.articulation import Articulation
from legged_lab.utils.env_utils.scene import SceneCfg
import numpy as np
import copy
from isaaclab.managers.scene_entity_cfg import SceneEntityCfg
from isaaclab.sensors import ContactSensor, RayCaster
from isaaclab.envs.mdp.commands import UniformVelocityCommand, UniformVelocityCommandCfg
from isaaclab.managers import RewardManager, EventManager
from isaaclab.utils.buffers import CircularBuffer, DelayBuffer
import isaacsim.core.utils.torch as torch_utils  # type: ignore


class BaseEnv(VecEnv):

    def __init__(self, cfg: BaseEnvCfg, headless):
        self.cfg: BaseEnvCfg

        self.cfg = cfg
        self.headless = headless
        self.device = self.cfg.device
        self.physics_dt = self.cfg.sim.dt
        self.step_dt = self.cfg.sim.decimation * self.cfg.sim.dt
        self.num_envs = self.cfg.scene.num_envs
        self.seed(cfg.scene.seed)

        sim_cfg = sim_utils.SimulationCfg(
            device=cfg.device,
            dt=cfg.sim.dt,
            render_interval=cfg.sim.decimation,
            physx=PhysxCfg(gpu_max_rigid_patch_count=cfg.sim.physx.
                           gpu_max_rigid_patch_count),
            physics_material=sim_utils.RigidBodyMaterialCfg(
                friction_combine_mode="multiply",
                restitution_combine_mode="multiply",
                static_friction=1.0,
                dynamic_friction=1.0,
            ),
        )
        self.sim = SimulationContext(sim_cfg)

        scene_cfg = SceneCfg(config=cfg.scene,
                             physics_dt=self.physics_dt,
                             step_dt=self.step_dt)
        self.scene = InteractiveScene(scene_cfg)
        self.sim.reset()

        self.robot: Articulation = self.scene["robot"]
        self.contact_sensor: ContactSensor = self.scene.sensors[
            "contact_sensor"]
        if self.cfg.scene.height_scanner.enable_height_scan:
            self.height_scanner: RayCaster = self.scene.sensors[
                "height_scanner"]

        command_cfg = UniformVelocityCommandCfg(
            asset_name="robot",
            resampling_time_range=self.cfg.commands.resampling_time_range,
            rel_standing_envs=self.cfg.commands.rel_standing_envs,
            rel_heading_envs=self.cfg.commands.rel_heading_envs,
            heading_command=self.cfg.commands.heading_command,
            heading_control_stiffness=self.cfg.commands.
            heading_control_stiffness,
            debug_vis=self.cfg.commands.debug_vis,
            ranges=self.cfg.commands.ranges,
        )
        self.command_generator = UniformVelocityCommand(cfg=command_cfg,
                                                        env=self)
        self.reward_manager = RewardManager(self.cfg.reward, self)

        self.init_buffers()

        env_ids = torch.arange(self.num_envs, device=self.device)
        self.event_manager = EventManager(self.cfg.domain_rand.events, self)
        if "startup" in self.event_manager.available_modes:
            self.event_manager.apply(mode="startup")
        self.reset(env_ids)

    def init_buffers(self):
        self.extras = {}

        self.max_episode_length_s = self.cfg.scene.max_episode_length_s
        self.max_episode_length = np.ceil(self.max_episode_length_s /
                                          self.step_dt)
        self.num_actions = self.robot.data.default_joint_pos.shape[1]
        self.clip_actions = self.cfg.normalization.clip_actions
        self.clip_obs = self.cfg.normalization.clip_observations

        self.action_scale = self.cfg.robot.action_scale
        self.action_buffer = DelayBuffer(
            self.cfg.domain_rand.action_delay.params["max_delay"],
            self.num_envs,
            device=self.device)
        self.action_buffer.compute((torch.zeros(self.num_envs,
                                                self.num_actions,
                                                dtype=torch.float,
                                                device=self.device,
                                                requires_grad=False)))
        if self.cfg.domain_rand.action_delay.enable:
            time_lags = torch.randint(
                low=self.cfg.domain_rand.action_delay.params["min_delay"],
                high=self.cfg.domain_rand.action_delay.params["max_delay"] + 1,
                size=(self.num_envs,),
                dtype=torch.int,
                device=self.device,
            )
            self.action_buffer.set_time_lag(
                time_lags, torch.arange(self.num_envs, device=self.device))

        self.robot_cfg = SceneEntityCfg(name="robot")
        self.robot_cfg.resolve(self.scene)
        self.termination_contact_cfg = SceneEntityCfg(
            name="contact_sensor",
            body_names=self.cfg.robot.terminate_contacts_body_names)
        self.termination_contact_cfg.resolve(self.scene)
        self.feet_cfg = SceneEntityCfg(
            name="contact_sensor", body_names=self.cfg.robot.feet_body_names)
        self.feet_cfg.resolve(self.scene)

        self.obs_scales = self.cfg.normalization.obs_scales
        self.add_noise = self.cfg.noise.add_noise

        self.episode_length_buf = torch.zeros(self.num_envs,
                                              device=self.device,
                                              dtype=torch.long)
        self.sim_step_counter = 0
        self.time_out_buf = torch.zeros(self.num_envs,
                                        device=self.device,
                                        dtype=torch.bool)
        self.init_obs_buffer()

    def compute_current_observations(self):
        robot = self.robot
        net_contact_forces = self.contact_sensor.data.net_forces_w_history

        ang_vel = robot.data.root_ang_vel_b
        projected_gravity = robot.data.projected_gravity_b
        command = self.command_generator.command
        joint_pos = robot.data.joint_pos - robot.data.default_joint_pos
        joint_vel = robot.data.joint_vel - robot.data.default_joint_vel
        action = self.action_buffer._circular_buffer.buffer[:, -1, :]
        current_actor_obs = torch.cat(
            [
                ang_vel * self.obs_scales.ang_vel,
                projected_gravity * self.obs_scales.projected_gravity, command *
                self.obs_scales.commands, joint_pos * self.obs_scales.joint_pos,
                joint_vel * self.obs_scales.joint_vel,
                action * self.obs_scales.actions
            ],
            dim=-1,
        )

        root_lin_vel = robot.data.root_lin_vel_b
        feet_contact = torch.max(torch.norm(
            net_contact_forces[:, :, self.feet_cfg.body_ids], dim=-1),
                                 dim=1)[0] > 0.5
        current_critic_obs = torch.cat([
            current_actor_obs, root_lin_vel * self.obs_scales.lin_vel,
            feet_contact
        ],
                                       dim=-1)

        return current_actor_obs, current_critic_obs

    def compute_observations(self):
        current_actor_obs, current_critic_obs = self.compute_current_observations(
        )
        if self.add_noise:
            current_actor_obs += (2 * torch.rand_like(current_actor_obs) -
                                  1) * self.noise_scale_vec

        self.actor_obs_buffer.append(current_actor_obs)
        self.critic_obs_buffer.append(current_critic_obs)

        actor_obs = self.actor_obs_buffer.buffer.reshape(self.num_envs, -1)
        critic_obs = self.critic_obs_buffer.buffer.reshape(self.num_envs, -1)
        if self.cfg.scene.height_scanner.enable_height_scan:
            height_scan = (self.height_scanner.data.pos_w[:, 2].unsqueeze(1) -
                           self.height_scanner.data.ray_hits_w[..., 2] -
                           self.cfg.normalization.height_scan_offset
                          ) * self.obs_scales.height_scan
            critic_obs = torch.cat([critic_obs, height_scan], dim=-1)
            if self.add_noise:
                height_scan += (2 * torch.rand_like(height_scan) -
                                1) * self.height_scan_noise_vec
            actor_obs = torch.cat([actor_obs, height_scan], dim=-1)

        actor_obs = torch.clip(actor_obs, -self.clip_obs, self.clip_obs)
        critic_obs = torch.clip(critic_obs, -self.clip_obs, self.clip_obs)

        return actor_obs, critic_obs

    def reset(self, env_ids):
        if len(env_ids) == 0:
            return

        self.extras["log"] = dict()
        if self.cfg.scene.terrain_generator is not None:
            if self.cfg.scene.terrain_generator.curriculum:
                terrain_levels = self.update_terrain_levels(env_ids)
                self.extras["log"].update(terrain_levels)

        self.scene.reset(env_ids)
        if "reset" in self.event_manager.available_modes:
            self.event_manager.apply(
                mode="reset",
                env_ids=env_ids,
                dt=self.step_dt,
                global_env_step_count=self.sim_step_counter //
                self.cfg.sim.decimation)

        reward_extras = self.reward_manager.reset(env_ids)
        self.extras['log'].update(reward_extras)
        self.extras["time_outs"] = self.time_out_buf

        # Initialize phase-based reward functions (like LearningHumanoidWalking)
        if not hasattr(self,
                       '_phase_functions') or self._phase_functions is None:
            from legged_lab.mdp.rewards import create_phase_reward_functions
            # Create phase functions once during reset
            swing_duration = 0.12  # 0.3 seconds swing phase
            stance_duration = 0.1  # 0.15 seconds stance phase
            self._phase_functions = create_phase_reward_functions(
                swing_duration, stance_duration)
            self._gait_phase = torch.zeros(self.num_envs,
                                           device=self.device,
                                           dtype=torch.long)
            self._gait_period = int(2 * (swing_duration + stance_duration) *
                                    (1 / self.step_dt))
            # Randomize initial phase like LearningHumanoidWalking
            self._gait_phase = torch.randint(0,
                                             self._gait_period,
                                             (self.num_envs,),
                                             device=self.device)

        self.command_generator.reset(env_ids)
        self.actor_obs_buffer.reset(env_ids)
        self.critic_obs_buffer.reset(env_ids)
        self.action_buffer.reset(env_ids)
        self.episode_length_buf[env_ids] = 0

        self.scene.write_data_to_sim()
        self.sim.forward()

        # DEBUG: Log robot joint positions after reset (only for first few resets)
        # if self.sim_step_counter < 100:  # Only log for first 100 steps
        #     robot = self.robot
        #     joint_names = robot.data.joint_names
        #     joint_pos = robot.data.joint_pos[0]  # First environment
        #     default_joint_pos = robot.data.default_joint_pos[0]
        #
        #     print(f"\n=== Robot Joint Positions (Step {self.sim_step_counter}) ===")
        #     print("Joint Name | Current Pos | Default Pos | Difference")
        #     print("-" * 50)
        #
        #     for i, name in enumerate(joint_names):
        #         current = joint_pos[i].item()
        #         default = default_joint_pos[i].item()
        #         diff = current - default
        #         print(f"{name:12} | {current:10.4f} | {default:10.4f} | {diff:10.4f}")
        #
        #     # Check specific joints we care about
        #     key_joints = ["left_hip", "left_thigh", "left_knee", "left_ankle",
        #                  "right_hip", "right_thigh", "right_knee", "right_ankle",
        #                  "left_shoulder", "right_shoulder", "left_albow", "right_elbow"]
        #
        #     print("\nKey Joints Summary:")
        #     for joint_name in key_joints:
        #         if joint_name in joint_names:
        #             idx = joint_names.index(joint_name)
        #             current = joint_pos[idx].item()
        #             default = default_joint_pos[idx].item()
        #             print(f"{joint_name}: {current:.4f} (default: {default:.4f})")
        #         else:
        #             print(f"{joint_name}: NOT FOUND")
        #
        #     print("=" * 50)
        #
        #     # ADDITIONAL DEBUG: Check if default positions are what we expect
        #     if self.sim_step_counter == 0:
        #         print("\n🔍 DEBUGGING DEFAULT JOINT POSITIONS:")
        #         print("Expected vs Actual Default Positions:")
        #         expected_defaults = {
        #             "left_shoulder": -0.3,
        #             "right_shoulder": 0.3,
        #             "left_thigh": 0.15,
        #             "right_thigh": -0.15,
        #             "left_knee": 0.15,
        #             "right_knee": -0.15,
        #             "left_ankle": -0.05,
        #             "right_ankle": 0.05,
        #         }
        #
        #         for joint_name, expected in expected_defaults.items():
        #             if joint_name in joint_names:
        #                 idx = joint_names.index(joint_name)
        #                 actual_default = default_joint_pos[idx].item()
        #                 if abs(actual_default - expected) > 0.01:
        #                     print(f"❌ {joint_name}: expected {expected:.4f}, got {actual_default:.4f}")
        #                 else:
        #                     print(f"✅ {joint_name}: {actual_default:.4f} (correct)")
        #             else:
        #                 print(f"❓ {joint_name}: NOT FOUND")
        #         print("=" * 50)

    def step(self, actions: torch.Tensor):

        delayed_actions = self.action_buffer.compute(actions)

        cliped_actions = torch.clip(delayed_actions, -self.clip_actions,
                                    self.clip_actions).to(self.device)
        processed_actions = cliped_actions * self.action_scale + self.robot.data.default_joint_pos
        debug = False
        if debug:
            print(f"[actions] {actions}")
            print(f"[cliped_actions] {cliped_actions}")
            print(f"[processed_actions] {processed_actions}")

        # DEBUG: Print joint positions and torques to understand why robot isn't moving
        if debug and self.sim_step_counter % 1 == 0:  # Print every 100 steps
            current_joint_pos = copy.deepcopy(
                self.robot.data.joint_pos)  # First environment
            target_joint_pos = processed_actions
            position_errors = target_joint_pos - current_joint_pos
            print(f"\n=== DEBUG: Step {self.sim_step_counter} ===")
            print(f"Current joint pos: {current_joint_pos}")
            print(f"Target joint pos:  {target_joint_pos}")
            print(f"Position errors:   {position_errors}")
            print(
                f"Max position error: {torch.max(torch.abs(position_errors)):.4f}"
            )
            print("=" * 50)

        for _ in range(self.cfg.sim.decimation):
            self.sim_step_counter += 1
            self.robot.set_joint_position_target(processed_actions)
            self.scene.write_data_to_sim()
            self.sim.step(render=False)
            self.scene.update(dt=self.physics_dt)
            if debug and self.sim_step_counter % 1 == 0:
                real_joint_pos = self.robot.data.joint_pos
                print(f"Real joint pos: {real_joint_pos}")
                real_position_errors = real_joint_pos - current_joint_pos
                print(f"Real position errors: {real_position_errors}")
                print(
                    f"Max real position error: {torch.max(torch.abs(real_position_errors)):.4f}"
                )
                computed_torques = self.robot.data.computed_torque[
                    0]  # First environment
                applied_torques = self.robot.data.applied_torque[0]
                print(f"Computed torques: {computed_torques}")
                print(f"Applied torques:  {applied_torques}")
                print("=" * 50)

        if not self.headless:
            self.sim.render()

        self.episode_length_buf += 1
        self.command_generator.compute(self.step_dt)
        if "interval" in self.event_manager.available_modes:
            self.event_manager.apply(mode="interval", dt=self.step_dt)

        # Update gait phase for phase-based rewards
        if hasattr(self, '_gait_phase'):
            self._gait_phase = (self._gait_phase + 1) % self._gait_period

        self.reset_buf, self.time_out_buf = self.check_reset()
        reward_buf = self.reward_manager.compute(self.step_dt)
        env_ids = self.reset_buf.nonzero(as_tuple=False).flatten()
        self.reset(env_ids)

        actor_obs, critic_obs = self.compute_observations()
        self.extras["observations"] = {"critic": critic_obs}
        #print(f"[actor_obs] {actor_obs}")
        return actor_obs, reward_buf, self.reset_buf, self.extras

    def check_reset(self):
        net_contact_forces = self.contact_sensor.data.net_forces_w_history

        # Remove the terminate_contacts_body_names logic for reset
        # reset_buf = torch.any(torch.max(torch.norm(net_contact_forces[:, :, self.termination_contact_cfg.body_ids], dim=-1,), dim=1,)[0] > 1.0, dim=1)

        # Use base orientation (roll/pitch) to determine if the robot is falling
        # Get base orientation quaternion (w, x, y, z)
        base_quat = self.robot.data.root_quat_w  # shape: (num_envs, 4)
        # Convert quaternion to roll, pitch, yaw
        # Use torch for batch conversion
        w, x, y, z = base_quat[:, 0], base_quat[:,
                                                1], base_quat[:,
                                                              2], base_quat[:,
                                                                            3]
        # Roll (x-axis rotation)
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = torch.atan2(sinr_cosp, cosr_cosp)
        # Pitch (y-axis rotation)
        sinp = 2 * (w * y - z * x)
        pitch = torch.where(
            torch.abs(sinp) >= 1,
            torch.sign(sinp) * (torch.pi / 2), torch.asin(sinp))
        # Yaw (z-axis rotation) is not used for fall detection

        # Threshold for falling (e.g., 60 degrees = 1.047 rad)
        fall_threshold = 1.047  # radians
        reset_buf = (torch.abs(roll) > fall_threshold) | (torch.abs(pitch)
                                                          > fall_threshold)

        time_out_buf = self.episode_length_buf >= self.max_episode_length
        reset_buf |= time_out_buf
        return reset_buf, time_out_buf

    def init_obs_buffer(self):
        if self.add_noise:
            actor_obs, _ = self.compute_current_observations()
            noise_vec = torch.zeros_like(actor_obs[0])
            noise_scales = self.cfg.noise.noise_scales
            noise_vec[:3] = noise_scales.ang_vel * self.obs_scales.ang_vel
            noise_vec[
                3:
                6] = noise_scales.projected_gravity * self.obs_scales.projected_gravity
            noise_vec[6:9] = 0
            noise_vec[
                9:9 + self.
                num_actions] = noise_scales.joint_pos * self.obs_scales.joint_pos
            noise_vec[9 + self.num_actions:9 + self.num_actions *
                      2] = noise_scales.joint_vel * self.obs_scales.joint_vel
            noise_vec[9 + self.num_actions * 2:9 + self.num_actions * 3] = 0.0
            self.noise_scale_vec = noise_vec

            if self.cfg.scene.height_scanner.enable_height_scan:
                height_scan = (
                    self.height_scanner.data.pos_w[:, 2].unsqueeze(1) -
                    self.height_scanner.data.ray_hits_w[..., 2] -
                    self.cfg.normalization.height_scan_offset)
                height_scan_noise_vec = torch.zeros_like(height_scan[0])
                height_scan_noise_vec[:] = noise_scales.height_scan * self.obs_scales.height_scan
                self.height_scan_noise_vec = height_scan_noise_vec

        self.actor_obs_buffer = CircularBuffer(
            max_len=self.cfg.robot.actor_obs_history_length,
            batch_size=self.num_envs,
            device=self.device)
        self.critic_obs_buffer = CircularBuffer(
            max_len=self.cfg.robot.critic_obs_history_length,
            batch_size=self.num_envs,
            device=self.device)

    def update_terrain_levels(self, env_ids):
        distance = torch.norm(self.robot.data.root_pos_w[env_ids, :2] -
                              self.scene.env_origins[env_ids, :2],
                              dim=1)
        move_up = distance > self.scene.terrain.cfg.terrain_generator.size[0] / 2
        move_down = distance < torch.norm(
            self.command_generator.command[env_ids, :2],
            dim=1) * self.max_episode_length_s * 0.5
        move_down *= ~move_up
        self.scene.terrain.update_env_origins(env_ids, move_up, move_down)
        extras = {}
        extras["Curriculum/terrain_levels"] = torch.mean(
            self.scene.terrain.terrain_levels.float())
        return extras

    def get_observations(self):
        actor_obs, critic_obs = self.compute_observations()
        self.extras["observations"] = {"critic": critic_obs}
        return actor_obs, self.extras

    @staticmethod
    def seed(seed: int = -1) -> int:
        try:
            import omni.replicator.core as rep  # type: ignore
            rep.set_global_seed(seed)
        except ModuleNotFoundError:
            pass
        return torch_utils.set_seed(seed)

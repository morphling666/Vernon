import torch
import math
from engine.robotics.controller import Controller
import numpy as np
import yaml


class WholeBodyController(Controller):

    def __init__(self, name, robot, motion_path) -> None:
        super().__init__(name)
        self._motion_data = torch.load(motion_path, map_location='cpu')
        self._step = 0
        self._traj_id = 0
        self._robot = robot
        print(f"shape={self._motion_data.shape}")
        for j in range(0, self._motion_data.shape[1]):
            print(f"motion seq={self._motion_data[0, j, 16:24]}")

    def step(self, states):
        left_thigh_phase = 1 if (self._step // 8) % 2 == 0 else -1
        right_thigh_phase = -1 if (self._step // 8) % 2 == 0 else 1
        ankle_phase = 0 if (self._step // 8) % 2 == 0 else 1
        robot_state = {}
        robot_state[1] = 0
        robot_state[2] = left_thigh_phase * math.pi / 24
        robot_state[3] = 0
        robot_state[4] = 0
        robot_state[5] = 0  #ankle_phase * math.pi / 24
        #right foot
        robot_state[6] = 0
        robot_state[7] = right_thigh_phase * math.pi / 24
        robot_state[8] = 0
        robot_state[9] = 0
        robot_state[10] = 0  #ankle_phase * math.pi / 24
        self._step = self._step + 1
        # states = self._motion_data[self._traj_id, self._step, 16:24]
        # robot_state = {}
        # #left foot
        # robot_state[1] = states[0]
        # robot_state[2] = states[1]
        # robot_state[3] = 0
        # robot_state[4] = -states[2]
        # robot_state[5] = states[3]
        # #right foot
        # robot_state[6] = states[4]
        # robot_state[7] = states[5]
        # robot_state[8] = 0
        # robot_state[9] = -states[6]
        # robot_state[10] = states[7]

        # self._step = self._step + 1
        # if self._step >= self._motion_data.shape[1]:
        #     self._step = self._motion_data.shape[1] - 1
        return robot_state


class Config:

    def __init__(self, file_path) -> None:
        with open(file_path) as f:
            config = yaml.load(f, Loader=yaml.FullLoader)

            # self.control_dt = config["control_dt"]

            # self.msg_type = config["msg_type"]
            # self.imu_type = config["imu_type"]

            # self.weak_motor = []
            # if "weak_motor" in config:
            #     self.weak_motor = config["weak_motor"]

            # self.lowcmd_topic = config["lowcmd_topic"]
            # self.lowstate_topic = config["lowstate_topic"]

            self.policy_path = config["policy_path"]

            self.joint2motor_idx = config["joint2motor_idx"]
            # self.kps = config["kps"]
            # self.kds = config["kds"]
            self.default_joint_pos = np.array(config["default_joint_pos"],
                                              dtype=np.float32)

            # if "torso_idx" in config:
            #     self.torso_idx = config["torso_idx"]

            # self.ang_vel_scale = config["ang_vel_scale"]
            # self.dof_pos_scale = config["dof_pos_scale"]
            # self.dof_vel_scale = config["dof_vel_scale"]
            # self.action_scale = config["action_scale"]
            # self.command_scale = np.array(config["command_scale"],
            #                               dtype=np.float32)

            self.num_actions = config["num_actions"]
            self.num_obs = config["num_obs"]

            self.history_length = config["history_length"]
            self.command_range = config["command_range"]


import os


class RLWholeBodyController(Controller):

    def __init__(self, name, robot, project_path, config) -> None:
        super().__init__(name)

        self._robot = robot

        self.config = config
        print(
            f"project_path={project_path}, policy_path={self.config.policy_path}"
        )
        self.policy = torch.jit.load(
            os.path.join(project_path, self.config.policy_path)).eval()

        # action_data = torch.load(project_path + "/assets/all_actions_data.pt",
        #                          map_location='cpu')
        # obs_data = torch.load(project_path + "/assets/all_obs_data.pt",
        #                       map_location='cpu')
        # for j in range(0, action_data.shape[0]):
        #     print(f"action_data={action_data[j][0]}")
        # for j in range(0, obs_data.shape[0]):
        #     print(f"obs_data={obs_data[j]}")
        # cmd = {}
        # for i in range(len(self.config.joint2motor_idx)):
        #     pos = self.config.default_joint_pos[i]
        #     cmd[self.config.joint2motor_idx[i]] = pos
        # self._robot.set_cmd(cmd)

        self.joint_pos = np.zeros(self.config.num_actions, dtype=np.float32)
        self.joint_vel = np.zeros(self.config.num_actions, dtype=np.float32)
        self.action = np.zeros(self.config.num_actions, dtype=np.float32)

        self.current_obs = np.zeros(self.config.num_obs, dtype=np.float32)
        self.current_obs_history = np.zeros(
            (self.config.history_length, self.config.num_obs), dtype=np.float32)

        self.clip_min_command = np.array(
            [
                self.config.command_range["lin_vel_x"][0],
                self.config.command_range["lin_vel_y"][0],
                self.config.command_range["ang_vel_z"][0],
            ],
            dtype=np.float32,
        )
        self.clip_max_command = np.array(
            [
                self.config.command_range["lin_vel_x"][1],
                self.config.command_range["lin_vel_y"][1],
                self.config.command_range["ang_vel_z"][1],
            ],
            dtype=np.float32,
        )

        for _ in range(50):
            with torch.inference_mode():
                obs = self.current_obs_history.reshape(1, -1).astype(np.float32)
                self.policy(torch.from_numpy(obs))

        self.first_run = True

    def step(self, states):
        for i in range(len(self.config.joint2motor_idx)):
            pos, vel = states[self.config.joint2motor_idx[i]]
            self.joint_pos[i] = pos
            self.joint_vel[i] = vel
            print(
                f"motorid={self.config.joint2motor_idx[i]}, pos={pos}, vel={vel}"
            )

        # quat = self.low_state.imu_state.quaternion
        # ang_vel = np.array([self.low_state.imu_state.gyroscope],
        #                    dtype=np.float32)
        ang_vel = np.array([0, 0, 0], dtype=np.float32)
        # if self.config.imu_type == "torso":
        #     waist_yaw = self.low_state.motor_state[self.config.torso_idx].q
        #     waist_yaw_omega = self.low_state.motor_state[
        #         self.config.torso_idx].dq
        #     quat, ang_vel = transform_imu_data(waist_yaw=waist_yaw,
        #                                        waist_yaw_omega=waist_yaw_omega,
        #                                        imu_quat=quat,
        #                                        imu_omega=ang_vel)

        # gravity_orientation = get_gravity_orientation(quat)
        gravity_orientation = np.zeros(3)
        gravity_orientation[2] = -1
        # joint_pos = (self.joint_pos -
        #              self.config.default_joint_pos) * self.config.dof_pos_scale
        # joint_vel = self.joint_vel * self.config.dof_vel_scale
        # ang_vel = ang_vel * self.config.ang_vel_scale
        joint_pos = self.joint_pos
        joint_vel = self.joint_vel
        ang_vel = ang_vel

        # command = np.array([
        #     self.remote_controller.ly, -self.remote_controller.lx,
        #     -self.remote_controller.rx
        # ],
        #                    dtype=np.float32)
        command = np.array([0, 0, 0], dtype=np.float32)
        # command *= self.config.command_scale
        command = np.clip(command, self.clip_min_command, self.clip_max_command)

        num_actions = self.config.num_actions
        self.current_obs[:3] = ang_vel
        self.current_obs[3:6] = gravity_orientation
        self.current_obs[6:9] = command
        self.current_obs[9:9 + num_actions] = joint_pos
        self.current_obs[9 + num_actions:9 + num_actions * 2] = joint_vel
        self.current_obs[9 + num_actions * 2:9 + num_actions * 3] = self.action

        if self.first_run:
            self.current_obs_history[:] = self.current_obs.reshape(1, -1)
            self.first_run = False
        else:
            self.current_obs_history = np.concatenate(
                (self.current_obs_history[1:], self.current_obs.reshape(1, -1)),
                axis=0)

        obs = self.current_obs_history.reshape(1, -1).astype(np.float32)
        self.action = self.policy(torch.from_numpy(obs).clip(-100, 100)).clip(
            -100, 100).detach().numpy().squeeze()

        # target_dof_pos = self.config.default_joint_pos + self.action * self.config.action_scale
        cmd = {}
        for i in range(len(self.config.joint2motor_idx)):
            cmd[self.config.joint2motor_idx[i]] = self.action[i] * 0.25
            print(
                f"motor={self.config.joint2motor_idx[i]}, action={self.action[i]}"
            )

        return cmd

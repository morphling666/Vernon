# import torch
import numpy as np
import onnxruntime as ort
from engine.robotics.controller import Controller

# class WholeBodyController(Controller):

#     def __init__(self, name, robot, motion_path) -> None:
#         super().__init__(name)
#         self.policy_data = torch.load(
#             motion_path,
#             map_location='cpu',
#             weights_only=False,
#         )
#         self._actions = torch.FloatTensor(self.policy_data['actions'])
#         self._step = 0
#         self._max_iter = self._actions.shape[0]
#         self._robot = robot
#         print(f"shape={self._actions.shape}")
#         for i in range(0, self._actions.shape[0]):
#             print(f"step: {i}, action seq={self._actions[i]}")

#     def step(self, states):
#         robot_state = {}
#         if self._step >= self._max_iter:
#             for i in range(self._actions.shape[1]):
#                 robot_state[i + 1] = 0
#             return robot_state
#         for i in range(self._actions.shape[1]):
#             robot_state[i + 1] = self._actions[self._step][i]
#         self._step = self._step + 1

#         return robot_state


class RLWholeBodyController(Controller):
    def __init__(self, name, robot, config) -> None:
        super().__init__(name)

        self._robot = robot

        self.config = config
        print(f"policy_path={self.config.policy_path}")
        # self.policy = torch.jit.load(self.config.policy_path).eval()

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
        # -----------------------------
        # ONNX Runtime session
        # -----------------------------
        self.session = ort.InferenceSession(
            self.config.policy_path,
            providers=["CPUExecutionProvider"],
        )
        self.input_name = self.session.get_inputs()[0].name
        self.output_name = self.session.get_outputs()[0].name

        self.joint_pos = np.zeros(self.config.num_actions, dtype=np.float32)
        self.joint_vel = np.zeros(self.config.num_actions, dtype=np.float32)
        self.action = np.zeros(self.config.num_actions, dtype=np.float32)

        self.current_obs = np.zeros(self.config.num_obs, dtype=np.float32)
        self.current_obs_history = np.zeros(
            (self.config.history_length, self.config.num_obs), dtype=np.float32
        )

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

        # for _ in range(50):
        #     with torch.inference_mode():
        #         obs = self.current_obs_history.reshape(1, -1).astype(np.float32)
        #         self.policy(torch.from_numpy(obs))
        # -----------------------------
        # Warm-up (important for RNN / history-based policies)
        # -----------------------------
        for _ in range(50):
            obs = self.current_obs_history.reshape(1, -1).astype(np.float32)
            self.session.run(
                [self.output_name],
                {self.input_name: obs},
            )

        self.first_run = True

    def step(self, states):
        # return states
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
        command = np.array([0.5, 0, 0], dtype=np.float32)
        # command *= self.config.command_scale
        command = np.clip(command, self.clip_min_command, self.clip_max_command)

        num_actions = self.config.num_actions
        self.current_obs[:3] = ang_vel
        self.current_obs[3:6] = gravity_orientation
        self.current_obs[6:9] = command
        self.current_obs[9 : 9 + num_actions] = joint_pos
        self.current_obs[9 + num_actions : 9 + num_actions * 2] = joint_vel
        self.current_obs[9 + num_actions * 2 : 9 + num_actions * 3] = (
            self.action
        )

        if self.first_run:
            self.current_obs_history[:] = self.current_obs.reshape(1, -1)
            self.first_run = False
        else:
            self.current_obs_history = np.concatenate(
                (self.current_obs_history[1:], self.current_obs.reshape(1, -1)),
                axis=0,
            )

        obs = self.current_obs_history.reshape(1, -1).astype(np.float32)
        # self.action = self.policy(torch.from_numpy(obs).clip(-100, 100)).clip(
        #     -100, 100).detach().numpy().squeeze()
        # -----------------------------
        # ONNX inference
        # -----------------------------
        action = self.session.run(
            [self.output_name],
            {self.input_name: obs},
        )[0]
        self.action = np.clip(action, -100.0, 100.0).squeeze()

        target_dof_pos = (
            self.config.default_joint_pos
            + self.action * self.config.action_scale
        )
        cmd = {}
        for i in range(len(self.config.joint2motor_idx)):
            cmd[self.config.joint2motor_idx[i]] = target_dof_pos[i]
            print(
                f"motor={self.config.joint2motor_idx[i]}, action={target_dof_pos[i]}"
            )

        return cmd

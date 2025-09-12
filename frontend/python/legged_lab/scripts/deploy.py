from typing import Union
import numpy as np
import time
import torch
import sys

from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber, ChannelFactoryInitialize
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_, unitree_hg_msg_dds__LowState_
from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowCmd_, unitree_go_msg_dds__LowState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_ as LowCmdHG
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_ as LowCmdGo
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_ as LowStateHG
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_ as LowStateGo
from unitree_sdk2py.utils.crc import CRC
from unitree_sdk2py.utils.thread import RecurrentThread

from common.command_helper import create_damping_cmd, create_zero_cmd, init_cmd_hg, init_cmd_go, MotorMode
from common.rotation_helper import get_gravity_orientation, transform_imu_data
from common.remote_controller import RemoteController, KeyMap
from config import Config


class Controller:

    def __init__(self, config: Config) -> None:
        self.config = config
        self.remote_controller = RemoteController()

        # Initialize the policy network

        self.policy = torch.jit.load(config.policy_path).eval()

        self.run_thread = RecurrentThread(interval=self.config.control_dt,
                                          target=self.run)  # 100Hz/50Hz

        # Initializing process variables
        self.qj = np.zeros(config.num_actions, dtype=np.float32)
        self.dqj = np.zeros(config.num_actions, dtype=np.float32)
        self.action = np.zeros(config.num_actions, dtype=np.float32)
        self.target_dof_pos = config.default_angles.copy()

        self.obs = np.zeros(config.num_obs, dtype=np.float32)
        self.obs_history = np.zeros((config.history_length, config.num_obs),
                                    dtype=np.float32)

        self.clip_min = np.array([
            self.config.cmd_range["lin_vel_x"][0],
            self.config.cmd_range["lin_vel_y"][0],
            self.config.cmd_range["ang_vel_z"][0]
        ],
                                 dtype=np.float32)
        self.clip_max = np.array([
            self.config.cmd_range["lin_vel_x"][1],
            self.config.cmd_range["lin_vel_y"][1],
            self.config.cmd_range["ang_vel_z"][1]
        ],
                                 dtype=np.float32)

        for _ in range(50):
            with torch.inference_mode():
                obs_tensor = self.obs_history.reshape(1, -1)
                obs_tensor = obs_tensor.astype(np.float32)
                self.policy(torch.from_numpy(obs_tensor))

        self.cmd = np.array([0.0, 0, 0])

        if config.msg_type == "hg":
            # g1 and h1_2 use the hg msg type
            self.low_cmd = unitree_hg_msg_dds__LowCmd_()
            self.low_state = unitree_hg_msg_dds__LowState_()
            self.mode_pr_ = MotorMode.PR
            self.mode_machine_ = 0

            self.lowcmd_publisher_ = ChannelPublisher(config.lowcmd_topic,
                                                      LowCmdHG)
            self.lowcmd_publisher_.Init()

            self.lowstate_subscriber = ChannelSubscriber(
                config.lowstate_topic, LowStateHG)
            self.lowstate_subscriber.Init(self.LowStateHgHandler, 10)

        elif config.msg_type == "go":
            # h1 uses the go msg type
            self.low_cmd = unitree_go_msg_dds__LowCmd_()
            self.low_state = unitree_go_msg_dds__LowState_()

            self.lowcmd_publisher_ = ChannelPublisher(config.lowcmd_topic,
                                                      LowCmdGo)
            self.lowcmd_publisher_.Init()

            self.lowstate_subscriber = ChannelSubscriber(
                config.lowstate_topic, LowStateGo)
            self.lowstate_subscriber.Init(self.LowStateGoHandler, 10)

        else:
            raise ValueError("Invalid msg_type")

        # wait for the subscriber to receive data
        self.wait_for_low_state()

        # Initialize the command msg
        if config.msg_type == "hg":
            init_cmd_hg(self.low_cmd, self.mode_machine_, self.mode_pr_)
        elif config.msg_type == "go":
            init_cmd_go(self.low_cmd, weak_motor=self.config.weak_motor)

        self.first_run = True

    def LowStateHgHandler(self, msg: LowStateHG):
        self.low_state = msg
        self.mode_machine_ = self.low_state.mode_machine
        self.remote_controller.set(self.low_state.wireless_remote)

    def LowStateGoHandler(self, msg: LowStateGo):
        self.low_state = msg
        self.remote_controller.set(self.low_state.wireless_remote)

    def send_cmd(self, cmd: Union[LowCmdGo, LowCmdHG]):
        cmd.crc = CRC().Crc(cmd)
        self.lowcmd_publisher_.Write(cmd)

    def stop(self):
        print("Select Button detected, Exit!")
        create_damping_cmd(self.low_cmd)
        self.send_cmd(self.low_cmd)
        time.sleep(0.5)
        sys.exit(0)

    def wait_for_low_state(self):
        while self.low_state.tick == 0:
            time.sleep(self.config.control_dt)
        print("Successfully connected to the robot.")

    def zero_torque_state(self):
        print("Enter zero torque state.")
        print("Waiting for the start signal to move to default pos...")
        while self.remote_controller.button[KeyMap.start] != 1:
            if self.remote_controller.button[KeyMap.select] == 1:
                self.stop()
            create_zero_cmd(self.low_cmd)
            self.send_cmd(self.low_cmd)
            time.sleep(self.config.control_dt)

    def move_to_default_pos(self):
        print("Moving to default pos.")
        # move time 2s
        total_time = 2
        num_step = int(total_time / self.config.control_dt)

        dof_idx = self.config.joint2motor_idx
        kps = self.config.kps
        kds = self.config.kds
        default_pos = self.config.default_angles
        dof_size = len(dof_idx)

        # record the current pos
        init_dof_pos = np.zeros(dof_size, dtype=np.float32)
        for i in range(dof_size):
            init_dof_pos[i] = self.low_state.motor_state[dof_idx[i]].q

        # move to default pos
        for i in range(num_step):
            if self.remote_controller.button[KeyMap.select] == 1:
                self.stop()
            alpha = i / num_step
            for j in range(dof_size):
                motor_idx = dof_idx[j]
                target_pos = default_pos[j]
                self.low_cmd.motor_cmd[motor_idx].q = init_dof_pos[j] * \
                    (1 - alpha) + target_pos * alpha
                self.low_cmd.motor_cmd[motor_idx].dq = 0
                self.low_cmd.motor_cmd[motor_idx].kp = kps[j]
                self.low_cmd.motor_cmd[motor_idx].kd = kds[j]
                self.low_cmd.motor_cmd[motor_idx].tau = 0
            self.send_cmd(self.low_cmd)
            time.sleep(self.config.control_dt)

    def default_pos_state(self):
        print("Enter default pos state.")
        print("Waiting for the Button A signal to Start Control...")
        while self.remote_controller.button[KeyMap.A] != 1:
            if self.remote_controller.button[KeyMap.select] == 1:
                self.stop()
            for i in range(len(self.config.joint2motor_idx)):
                motor_idx = self.config.joint2motor_idx[i]
                self.low_cmd.motor_cmd[
                    motor_idx].q = self.config.default_angles[i]
                self.low_cmd.motor_cmd[motor_idx].dq = 0
                self.low_cmd.motor_cmd[motor_idx].kp = self.config.kps[i]
                self.low_cmd.motor_cmd[motor_idx].kd = self.config.kds[i]
                self.low_cmd.motor_cmd[motor_idx].tau = 0
            self.send_cmd(self.low_cmd)
            time.sleep(self.config.control_dt)

    def run(self):
        # s_time = time.time()
        # Get the current joint position and velocity
        for i in range(len(self.config.joint2motor_idx)):
            self.qj[i] = self.low_state.motor_state[
                self.config.joint2motor_idx[i]].q
            self.dqj[i] = self.low_state.motor_state[
                self.config.joint2motor_idx[i]].dq

        # imu_state quaternion: w, x, y, z
        quat = self.low_state.imu_state.quaternion
        ang_vel = np.array([self.low_state.imu_state.gyroscope],
                           dtype=np.float32)

        if self.config.imu_type == "torso":
            waist_yaw = self.low_state.motor_state[self.config.torso_idx].q
            waist_yaw_omega = self.low_state.motor_state[
                self.config.torso_idx].dq
            quat, ang_vel = transform_imu_data(waist_yaw=waist_yaw,
                                               waist_yaw_omega=waist_yaw_omega,
                                               imu_quat=quat,
                                               imu_omega=ang_vel)

        # create observation
        gravity_orientation = get_gravity_orientation(quat)
        qj_obs = self.qj.copy()
        dqj_obs = self.dqj.copy()
        qj_obs = (qj_obs - self.config.default_angles) * \
            self.config.dof_pos_scale
        dqj_obs = dqj_obs * self.config.dof_vel_scale
        ang_vel = ang_vel * self.config.ang_vel_scale

        self.cmd = np.array([
            self.remote_controller.ly, -self.remote_controller.lx,
            -self.remote_controller.rx
        ],
                            dtype=np.float32)
        self.cmd *= self.config.cmd_scale
        self.cmd = np.clip(self.cmd, self.clip_min, self.clip_max)

        num_actions = self.config.num_actions
        self.obs[:3] = ang_vel
        self.obs[3:6] = gravity_orientation
        self.obs[6:9] = self.cmd
        self.obs[9:9 + num_actions] = qj_obs
        self.obs[9 + num_actions:9 + num_actions * 2] = dqj_obs
        self.obs[9 + num_actions * 2:9 + num_actions * 3] = self.action

        if self.first_run:
            self.obs_history[:] = self.obs.reshape(1, -1)
            self.first_run = False
        else:
            self.obs_history = np.concatenate(
                (self.obs_history[1:], self.obs.reshape(1, -1)), axis=0)

        # Get the action from the policy network
        obs_tensor = self.obs_history.reshape(1, -1)
        obs_tensor = obs_tensor.astype(np.float32)
        # print("1", time.time() - s_time)

        self.action = self.policy(torch.from_numpy(obs_tensor).clip(
            -100, 100)).clip(-100, 100).detach().numpy().squeeze()
        # print("2", time.time() - s_time)

        # transform action to target_dof_pos
        target_dof_pos = self.config.default_angles + \
            self.action * self.config.action_scale

        # Build low cmd
        for i in range(len(self.config.joint2motor_idx)):
            motor_idx = self.config.joint2motor_idx[i]
            self.low_cmd.motor_cmd[motor_idx].q = target_dof_pos[i]
            self.low_cmd.motor_cmd[motor_idx].dq = 0
            self.low_cmd.motor_cmd[motor_idx].kp = self.config.kps[i]
            self.low_cmd.motor_cmd[motor_idx].kd = self.config.kds[i]
            self.low_cmd.motor_cmd[motor_idx].tau = 0

        # send the command
        self.send_cmd(self.low_cmd)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("net", type=str, help="network interface")
    parser.add_argument("config",
                        type=str,
                        help="config file name in the configs folder",
                        default="g1.yaml")
    args = parser.parse_args()

    # Load config
    config_path = f"configs/{args.config}"
    config = Config(config_path)

    # Initialize DDS communication
    ChannelFactoryInitialize(0, args.net)

    controller = Controller(config)

    # Enter the zero torque state, press the start key to continue executing
    controller.zero_torque_state()

    # Move to the default position
    controller.move_to_default_pos()

    # Enter the default position state, press the A key to continue executing
    controller.default_pos_state()

    print("Start Control!")
    controller.run_thread.Start()

    try:
        while True:
            if controller.remote_controller.button[KeyMap.select] == 1:
                print("Select Button detected, Exit!")
                controller.run_thread.Wait()
                break
            time.sleep(0.01)
    except KeyboardInterrupt:
        controller.run_thread.Wait()

    # Enter the damping state
    create_damping_cmd(controller.low_cmd)
    controller.send_cmd(controller.low_cmd)
    time.sleep(0.2)
    print("Exit")

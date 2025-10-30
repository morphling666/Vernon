import sys
import os
import argparse
import math
import json

from examples.robot.server import RobotExecutor, RobotServer
from examples.robot.plugin import RobotPlugin
from device.feetech.st_servo import FeetechSTServo, FeetechSTServoManager, STS_MOVING_SPEED
from device.hiwonder.imu_usb.imu_usb import IMU
from device.hiwonder.pose import PoseManager
from engine.robotics.observer import Observer
from examples.robot.wbc import WholeBodyController, RLWholeBodyController
from examples.robot.config import Config
from engine.robotics.robot import Robot, ArticulationPhyxBody
from engine.robotics.joint import RevoluteJoint, deg_to_radian, radian_to_deg
from engine.serializer import ParamField
import numpy as np

from examples.robot.traj_gen import TrajectoryGenerator

project_path = os.path.abspath(os.path.dirname(__file__))


class Mudkip(Robot):

    def __init__(self, articulation, config):
        # TODO: key should be changed to RevoluteJoint
        super().__init__(articulation)
        self.init_states = {}
        self.config = config
        self.reset(config.reset_states)
        test_motor = False
        if test_motor:
            import time
            cmd = {}
            cmd_target = {}
            for i in range(4):
                cmd[3 * i + 1] = 0
                cmd[3 * i + 2] = -math.pi / 12
                cmd[3 * i + 3] = math.pi / 12
            cmd[13] = 0
            cmd[14] = 0
            ts_begin = time.time()
            # self.set_joint_cmd(cmd)
            cmd[2] = -math.pi / 3
            cmd[12] = -math.pi / 3
            self.set_joint_cmd(cmd)
            while 1:
                cur_states = self.get_joint_states()
                for i in cur_states.keys():
                    pos, vel = cur_states[i]
                    print(f"test motor id={i}, pos={pos}, vel={vel}")

    def reset(self, reset_states=None):
        if reset_states is None:
            print(f"No reset states, please calibrate first")
            return
        print("reset now")
        self.articulation.set_init_states(reset_states)
        motor_cmd = {}
        for id in reset_states.keys():
            motor_pos, joint_pos = reset_states[id]
            motor_cmd[id] = (motor_pos, STS_MOVING_SPEED)
        self.set_actuator_cmd(motor_cmd)


class MudkipArticulation(ArticulationPhyxBody):

    def __init__(self,
                 name,
                 actuator_manager: FeetechSTServoManager,
                 pose_manager: PoseManager = None):
        super().__init__(name, actuator_manager, pose_manager)
        self._motor_multiplier = {}
        # {id, (motor_pos, joint_pos)}
        self._init_motor_joint_states = {}
        self.generate_joint_map()

    def set_init_states(self, init_states):
        self._init_motor_joint_states = init_states

    def generate_joint_map(self):
        # right_front_hip_roll
        self.add_joint(
            1,
            RevoluteJoint(name="right_front_hip_roll",
                          child="right_front_hip",
                          parent="base_link",
                          actuator=self._actuator_manager.add_motor(1, True),
                          lower_limit=deg_to_radian(-80),
                          upper_limit=deg_to_radian(5)))
        self._motor_multiplier[1] = -1
        # right_front_hip_pitch
        self.add_joint(
            2,
            RevoluteJoint(name="right_front_hip_pitch",
                          child="right_front_thigh",
                          parent="right_front_hip",
                          axis=np.array([0, 1, 0]),
                          actuator=self._actuator_manager.add_motor(2),
                          lower_limit=deg_to_radian(-90),
                          upper_limit=deg_to_radian(90)))

        self._motor_multiplier[2] = 1
        # right_front_knee
        self.add_joint(
            3,
            RevoluteJoint(name="right_front_knee",
                          child="right_front_calf",
                          parent="right_front_thigh",
                          axis=np.array([0, 1, 0]),
                          actuator=self._actuator_manager.add_motor(3),
                          lower_limit=deg_to_radian(-90),
                          upper_limit=deg_to_radian(90)))

        self._motor_multiplier[3] = 1
        # right_back_hip_roll
        self.add_joint(
            4,
            RevoluteJoint(name="right_back_hip_roll",
                          child="right_back_hip",
                          parent="base_link",
                          actuator=self._actuator_manager.add_motor(4, True),
                          lower_limit=deg_to_radian(-80),
                          upper_limit=deg_to_radian(5)))
        self._motor_multiplier[4] = -1
        # right_back_hip_pitch
        self.add_joint(
            5,
            RevoluteJoint(name="right_back_hip_pitch",
                          child="right_back_thigh",
                          parent="right_back_hip",
                          axis=np.array([0, 1, 0]),
                          actuator=self._actuator_manager.add_motor(5),
                          lower_limit=deg_to_radian(-60),
                          upper_limit=deg_to_radian(60)))

        self._motor_multiplier[5] = 1
        # right_back_knee
        self.add_joint(
            6,
            RevoluteJoint(name="right_back_knee",
                          child="right_back_calf",
                          parent="right_back_thigh",
                          axis=np.array([0, 1, 0]),
                          actuator=self._actuator_manager.add_motor(6),
                          lower_limit=deg_to_radian(-90),
                          upper_limit=deg_to_radian(90)))

        self._motor_multiplier[6] = 1
        # left_front_hip_roll
        self.add_joint(
            7,
            RevoluteJoint(name="left_front_hip_roll",
                          child="left_front_hip",
                          parent="base_link",
                          actuator=self._actuator_manager.add_motor(7, True),
                          lower_limit=deg_to_radian(-80),
                          upper_limit=deg_to_radian(5)))

        self._motor_multiplier[7] = -1
        # left_front_hip_pitch
        self.add_joint(
            8,
            RevoluteJoint(name="left_front_hip_pitch",
                          child="left_front_thigh",
                          parent="left_front_hip",
                          axis=np.array([0, 1, 0]),
                          actuator=self._actuator_manager.add_motor(8, True),
                          lower_limit=deg_to_radian(-90),
                          upper_limit=deg_to_radian(90)))

        self._motor_multiplier[8] = -1
        # left_front_knee
        self.add_joint(
            9,
            RevoluteJoint(name="left_front_knee",
                          child="left_front_calf",
                          parent="left_front_thigh",
                          axis=np.array([0, 1, 0]),
                          actuator=self._actuator_manager.add_motor(9, True),
                          lower_limit=deg_to_radian(-90),
                          upper_limit=deg_to_radian(90)))

        self._motor_multiplier[9] = -1
        # left_back_hip_roll
        self.add_joint(
            10,
            RevoluteJoint(name="left_back_hip_roll",
                          child="left_back_hip",
                          parent="base_link",
                          actuator=self._actuator_manager.add_motor(10, True),
                          lower_limit=deg_to_radian(-5),
                          upper_limit=deg_to_radian(80)))

        self._motor_multiplier[10] = -1
        # left_back_hip_pitch
        self.add_joint(
            11,
            RevoluteJoint(name="left_back_hip_pitch",
                          child="left_back_thigh",
                          parent="left_back_hip",
                          axis=np.array([0, 1, 0]),
                          actuator=self._actuator_manager.add_motor(11, True),
                          lower_limit=deg_to_radian(-90),
                          upper_limit=deg_to_radian(90)))

        self._motor_multiplier[11] = -1
        # left_back_knee
        self.add_joint(
            12,
            RevoluteJoint(name="left_back_knee",
                          child="left_back_calf",
                          parent="left_back_thigh",
                          axis=np.array([0, 1, 0]),
                          actuator=self._actuator_manager.add_motor(12, True),
                          lower_limit=deg_to_radian(-90),
                          upper_limit=deg_to_radian(90)))

        self._motor_multiplier[12] = -1
        # tail_bone

        self.add_joint(
            13,
            RevoluteJoint(name="tail_bone",
                          child="tail",
                          parent="base_link",
                          axis=np.array([0, 0, 1]),
                          actuator=self._actuator_manager.add_motor(13, True),
                          lower_limit=deg_to_radian(-30),
                          upper_limit=deg_to_radian(30)))

        self._motor_multiplier[13] = -1
        # neck
        self.add_joint(
            14,
            RevoluteJoint(name="neck",
                          child="head",
                          parent="base_link",
                          actuator=self._actuator_manager.add_motor(14),
                          lower_limit=deg_to_radian(-5),
                          upper_limit=deg_to_radian(20)))

        self._motor_multiplier[14] = 1

    def map_actuator_to_joint(self, actuator_states):
        joint_states = {}
        for id in actuator_states.keys():
            motor_pos, motor_vel = actuator_states[id]
            init_motor_pos, init_joint_pos = self._init_motor_joint_states[id]
            joint_pos = init_joint_pos + FeetechSTServo.pos_to_radian(
                (motor_pos - init_motor_pos) * self._motor_multiplier[id])
            joint_vel = FeetechSTServo.speed_to_rad_per_sec(
                motor_vel) * self._motor_multiplier[id]
            joint_states[id] = (joint_pos, joint_vel)
        return joint_states

    def map_joint_to_actuator(self, joint_cmd):
        motor_cmd = {}
        cur_states = self.get_joint_states()
        for id, target_pos in joint_cmd.items():
            init_motor_pos, init_joint_pos = self._init_motor_joint_states[id]
            joint = self._joints[id]
            cur_pos, cur_vel = cur_states[id]
            if cur_pos < joint.lower_limit or cur_pos > joint.upper_limit:
                target_pos = max(joint.lower_limit,
                                 min(target_pos, joint.upper_limit))
            print(f"motor {id}, target_pos={target_pos}")
            target_motor_pos = init_motor_pos + FeetechSTServo.radian_to_pos(
                (target_pos - init_joint_pos) * self._motor_multiplier[id])
            motor_cmd[id] = (target_motor_pos, STS_MOVING_SPEED)

        return motor_cmd

    def map_actuator_to_joint_forces(self, actuator_forces):
        forces = {}
        for id, tau in actuator_forces.items():
            forces[id] = tau * self._motor_multiplier[id]
        return forces


def calibrate_motor_states(robot, path):
    """
    Calibrate motor states by reading current actuator states and updating the YAML file.
    
    Args:
        robot: The robot instance to get actuator states from
        path: Path to the YAML file to update
    """
    import yaml
    # Read the existing YAML file
    with open(path, 'r') as f:
        config_data = yaml.load(f, Loader=yaml.FullLoader)
    loop = 10000
    while loop > 0:
        # Get current actuator states from the robot
        actuator_states = robot.get_actuator_states()

        # Create reset_states dictionary with motor_id as key and (motor_pos, joint_pos) as value
        reset_states = {}
        for motor_id, (motor_pos, motor_vel) in actuator_states.items():
            # Get corresponding joint position from the robot's articulation
            reset_states[motor_id] = (motor_pos, 0)

        # Update the reset_states in the config
        config_data['reset_states'] = reset_states
        print(f"Calibrating: {loop}")
        loop = loop - 1
    # Write the updated config back to the file
    with open(path, 'w') as f:
        yaml.dump(config_data, f, default_flow_style=False)

    print(f"Calibrated motor states saved to {path}")
    print(f"Reset states: {reset_states}")


def main():
    parser = argparse.ArgumentParser(description='Run mudkip.')
    parser.add_argument('--device_config',
                        type=str,
                        default="assets/mudkip.yaml",
                        help='Device Config file path')
    parser.add_argument('--calibrate',
                        type=bool,
                        default=False,
                        help='Calibrate robot initial state')
    parser.add_argument('--reset', type=bool, default=False, help='Reset robot')
    parser.add_argument('--enable_gui',
                        type=bool,
                        default=False,
                        help='Open GUI of robot')
    parser.add_argument('--test_motor',
                        type=bool,
                        default=False,
                        help='Reset robot')
    parser.add_argument('--traj_gen',
                        type=int,
                        default=0,
                        help='Generate robot trajectory')
    args = parser.parse_args()

    config_path = os.path.join(project_path, 'assets/mudkip.yaml')
    config = Config(args.device_config)

    # articulation = MudkipArticulation(
    #     name="Mudkip",
    #     actuator_manager=FeetechSTServoManager(config.motor_port,
    #                                            config.motor_baudrate),
    #     pose_manager=PoseManager(IMU(config.imu_port, config.imu_baudrate)))
    articulation = MudkipArticulation(name="Mudkip",
                                      actuator_manager=FeetechSTServoManager(
                                          config.motor_port,
                                          config.motor_baudrate))
    # calibrate motor states
    if args.calibrate:
        calibrate_motor_states(articulation,
                               os.path.join(project_path, "assets/mudkip.yaml"))

        return
    mudkip = Mudkip(articulation, config)
    # no need to run server, we just want to reset
    if args.reset or args.test_motor:
        return

    server = RobotServer("Mudkip server")
    if args.traj_gen > 0:
        generator = TrajectoryGenerator(mudkip, "traj.npz", args.traj_gen)
        server.add_system(system=generator)
    else:
        # controller = WholeBodyController(
        #     "RL-controller", mudkip,
        #     os.path.join(project_path, 'assets/policy.pt'))
        controller = RLWholeBodyController("RL-controller", mudkip, config)
        # observer = Observer("observer", mudkip)

        server.add_executor(RobotExecutor(mudkip, controller))
    # # enable gui
    # if args.enable_gui:
    #     server.add_plugin(RobotPlugin(robot=mudkip))

    server.run()


if __name__ == '__main__':
    main()

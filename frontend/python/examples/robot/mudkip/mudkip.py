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
from engine.robotics.robot import PhysRobot, Robot, ArticulationPhyxBody
from engine.robotics.joint import RevoluteJoint, deg_to_radian, radian_to_deg
from engine.serializer import ParamField
import numpy as np

project_path = os.path.abspath(os.path.dirname(__file__))


class Mudkip(Robot):

    init_states_mapping = ParamField(default={}, require=True, ui="Dict")
    # TODO: set to radio when support
    calibrate = ParamField(default=False, ui="Text")
    # TODO: set to dialog when support
    config_file = ParamField(default="assets/mudkip.yaml", ui="Text")

    def __init__(self, articulation, calibrate=False, test_motor=False):
        # TODO: key should be changed to RevoluteJoint
        super().__init__(articulation, self.generate_joint_map(motor_manager))
        self.calibrate = calibrate
        self.init_states = {}
        # {motor id, {joint_angle, motor angle}}
        self.reset()

        if test_motor:
            import time
            cmd = {}
            cmd_target = {}
            for i in range(1, 11):
                cmd[i] = 0
                cmd_target[i] = 0

            cmd[4] = math.pi / 2
            cmd[9] = math.pi / 2
            cmd_target[4] = math.pi / 6
            cmd_target[9] = math.pi / 6
            ts_begin = time.time()
            self.set_cmd(cmd)
            while 1:
                cur_states = self.get_states()
                for i in cur_states.keys():
                    pos, vel = cur_states[i]
                    print(f"motor id={i}, deg={radian_to_deg(pos)}")
                if (cur_states[4][0] >= cmd_target[4]) or (cur_states[9][0]
                                                           >= cmd_target[9]):
                    ts_end = time.time()
                    print(f"gap={ts_end-ts_begin:.3f}")
                    self.set_cmd(cmd_target)
                    break

    def generate_joint_map(self, motor_manager):
        joint_map = {}
        # right_front_hip_roll
        right_front_hip_roll = RevoluteJoint(name="right_front_hip_roll",
                                             child="right_front_hip",
                                             parent="base_link",
                                             actuator=motor_manager.add_motor(
                                                 1, True),
                                             lower_limit=deg_to_radian(5),
                                             upper_limit=deg_to_radian(-80))

        joint_map[1] = right_front_hip_roll
        # right_front_hip_pitch
        right_front_hip_pitch = RevoluteJoint(
            name="right_front_hip_pitch",
            child="right_front_thigh",
            parent="right_front_hip",
            axis=np.array([0, 1, 0]),
            actuator=motor_manager.add_motor(2),
            lower_limit=deg_to_radian(-90),
            upper_limit=deg_to_radian(90))

        joint_map[2] = right_front_hip_pitch
        # right_front_knee
        right_front_knee = RevoluteJoint(name="right_front_knee",
                                         child="right_front_calf",
                                         parent="right_front_thigh",
                                         axis=np.array([0, 1, 0]),
                                         actuator=motor_manager.add_motor(3),
                                         lower_limit=deg_to_radian(-90),
                                         upper_limit=deg_to_radian(90))

        joint_map[3] = right_front_knee
        # right_back_hip_roll
        right_back_hip_roll = RevoluteJoint(name="right_back_hip_roll",
                                            child="right_back_hip",
                                            parent="base_link",
                                            actuator=motor_manager.add_motor(
                                                4, True),
                                            lower_limit=deg_to_radian(-80),
                                            upper_limit=deg_to_radian(5))

        joint_map[4] = right_back_hip_roll
        # right_back_hip_pitch
        right_back_hip_pitch = RevoluteJoint(
            name="right_back_hip_pitch",
            child="right_back_thigh",
            parent="right_back_hip",
            axis=np.array([0, 1, 0]),
            actuator=motor_manager.add_motor(5),
            lower_limit=deg_to_radian(-60),
            upper_limit=deg_to_radian(60))

        joint_map[5] = right_back_hip_pitch
        # right_back_knee
        right_back_knee = RevoluteJoint(name="right_back_knee",
                                        child="right_back_calf",
                                        parent="right_back_thigh",
                                        axis=np.array([0, 1, 0]),
                                        actuator=motor_manager.add_motor(6),
                                        lower_limit=deg_to_radian(-90),
                                        upper_limit=deg_to_radian(90))

        joint_map[6] = right_back_knee
        # left_front_hip_roll
        left_front_hip_roll = RevoluteJoint(name="left_front_hip_roll",
                                            child="left_front_hip",
                                            parent="base_link",
                                            actuator=motor_manager.add_motor(
                                                7, True),
                                            lower_limit=deg_to_radian(-80),
                                            upper_limit=deg_to_radian(5))

        joint_map[7] = left_front_hip_roll
        # left_front_hip_pitch
        left_front_hip_pitch = RevoluteJoint(name="left_front_hip_pitch",
                                             child="left_front_thigh",
                                             parent="left_front_hip",
                                             axis=np.array([0, 1, 0]),
                                             actuator=motor_manager.add_motor(
                                                 8, True),
                                             lower_limit=deg_to_radian(-90),
                                             upper_limit=deg_to_radian(90))

        joint_map[8] = left_front_hip_pitch
        # left_front_knee
        left_front_knee = RevoluteJoint(name="left_front_knee",
                                        child="left_front_calf",
                                        parent="left_front_thigh",
                                        axis=np.array([0, 1, 0]),
                                        actuator=motor_manager.add_motor(
                                            9, True),
                                        lower_limit=deg_to_radian(-90),
                                        upper_limit=deg_to_radian(90))

        joint_map[9] = left_front_knee
        # left_back_hip_roll
        left_back_hip_roll = RevoluteJoint(name="left_back_hip_roll",
                                           child="left_back_hip",
                                           parent="base_link",
                                           actuator=motor_manager.add_motor(
                                               10, True),
                                           lower_limit=deg_to_radian(-5),
                                           upper_limit=deg_to_radian(80))

        joint_map[10] = left_back_hip_roll
        # left_back_hip_pitch
        left_back_hip_pitch = RevoluteJoint(name="left_back_hip_pitch",
                                            child="left_back_thigh",
                                            parent="left_back_hip",
                                            axis=np.array([0, 1, 0]),
                                            actuator=motor_manager.add_motor(
                                                11, True),
                                            lower_limit=deg_to_radian(-90),
                                            upper_limit=deg_to_radian(90))

        joint_map[11] = left_back_hip_pitch
        # left_back_knee
        left_back_knee = RevoluteJoint(name="left_back_knee",
                                       child="left_back_calf",
                                       parent="left_back_thigh",
                                       axis=np.array([0, 1, 0]),
                                       actuator=motor_manager.add_motor(
                                           12, True),
                                       lower_limit=deg_to_radian(-90),
                                       upper_limit=deg_to_radian(90))

        joint_map[12] = left_back_knee
        # tail_bone
        tail_bone = RevoluteJoint(name="tail_bone",
                                  child="tail",
                                  parent="base_link",
                                  axis=np.array([0, 0, 1]),
                                  actuator=motor_manager.add_motor(13, True),
                                  lower_limit=deg_to_radian(-30),
                                  upper_limit=deg_to_radian(30))

        joint_map[13] = tail_bone
        # neck
        neck = RevoluteJoint(name="neck",
                             child="head",
                             parent="base_link",
                             actuator=motor_manager.add_motor(14),
                             lower_limit=deg_to_radian(-10),
                             upper_limit=deg_to_radian(10))

        joint_map[14] = neck
        return joint_map

    def get_joint_states(self):
        joint_states = {}
        motor_states = self.motor_manager.get_motor_states()
        for id in motor_states.keys():
            motor_pos, motor_vel = motor_states[id]
            init_pos, init_motor_pos = self.init_states[id]
            joint_pos = init_pos + FeetechSTServo.pos_to_radian(
                (motor_pos - init_motor_pos) * self._motor_multiplier[id])
            joint_vel = FeetechSTServo.speed_to_rad_per_sec(
                motor_vel * self._motor_multiplier[id])
            joint_states[id] = (joint_pos + init_pos, joint_vel)

        return joint_states

    def record_states(self):
        # serialize
        motor_states = self.motor_manager.get_states()
        filename = os.path.join(project_path, self.config_file)
        print(f"record motor_states: {motor_states}")
        serializable_state = {
            str(id): [motor_pos, motor_vel]
            for id, (motor_pos, motor_vel) in motor_states.items()
        }
        with open(filename, "w") as f:
            json.dump(serializable_state, f, indent=2)
        print(f"Motor state saved to {filename}")

    def reset(self):
        if self.calibrate:
            print(f"Prepare calibrating:")
            return
        filename = os.path.join(project_path, self.config_file)
        motor_cmd = {}
        if os.path.exists(filename):
            with open(filename, "r") as f:
                loaded = json.load(f)
            # Convert lists back to tuples and keys to int
            for id_str, state in loaded.items():
                motor_id = int(id_str)
                motor_pos, motor_vel = state
                print(
                    f"motor {motor_id}, motor_pos={motor_pos}, motor_vel={motor_vel}"
                )
                motor_cmd[motor_id] = (motor_pos, STS_MOVING_SPEED)
                self.init_states_mapping[motor_id] = (0, motor_pos)
            self.motor_manager.set_cmd(motor_cmd)

    def set_joint_cmd(self, cmd):
        motor_cmd = {}
        for id, target_pos in cmd.items():
            init_pos, init_motor_pos = self.init_states_mapping[id]
            joint = self.joints_map[id]
            target_pos = max(joint.lower_limit,
                             min(target_pos, joint.upper_limit))
            print(f"motor {id}, target_pos={target_pos}")
            target_motor_pos = init_motor_pos + FeetechSTServo.radian_to_pos(
                (target_pos - init_pos) * self._motor_multiplier[id])
            motor_cmd[id] = (target_motor_pos, STS_MOVING_SPEED)

        self.motor_manager.set_cmd(motor_cmd)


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
    args = parser.parse_args()

    config_path = os.path.join(project_path, 'assets/mudkip.yaml')
    config = Config(args.device_config)

    articulation = ArticulationPhyxBody(
        name="Mudkip",
        actuator_manager=FeetechSTServoManager(config.motor_port,
                                               config.motor_baudrate),
        pose_manager=PoseManager(IMU(config.imu_port, config.imu_baudrate)))

    mudkip = Mudkip(articulation,
                    calibrate=args.calibrate,
                    test_motor=args.test_motor)
    # no need to run server, we just want to reset
    if args.reset or args.test_motor:
        return

    # controller = WholeBodyController(
    #     "RL-controller", riolu,
    #     os.path.join(project_path,
    #                  'assets/motion_data_walk_synthetic_knee_driven.pt'))
    controller = RLWholeBodyController("RL-controller", mudkip, config)
    observer = Observer("observer", mudkip)

    server = RobotServer("Mudkip server",
                         RobotExecutor(mudkip, observer, controller))
    # enable gui
    if args.enable_gui:
        server.add_plugin(RobotPlugin(robot=mudkip))

    server.run()


if __name__ == '__main__':
    main()

import sys
import os
import argparse
import math
import json

from examples.robot.server import RobotExecutor, RioluServer
from device.feetech.st_servo import FeetechSTServo, FeetechSTServoManager, STS_MOVING_SPEED
from engine.robotics.observer import Observer
from examples.robot.wbc import WholeBodyController, RLWholeBodyController, Config
from engine.robotics.robot import PhysRobot, RobotConfig
from engine.robotics.joint import RevoluteJoint, deg_to_radian, radian_to_deg
from engine.serializer import ParamField, Inspector

project_path = os.path.abspath(os.path.dirname(__file__))


class Riolu(PhysRobot):
    # TODO: set to radio when support
    calibrate = ParamField(default=False, ui="Text")
    # TODO: set to dialog when support
    config_file = ParamField(default="assets/riolu.json", ui="Text")

    def __init__(self, name, motor_manager, calibarte=False):
        # TODO: key should be changed to RevoluteJoint
        joints_map = self.generate_joint_map()

        super().__init__(name, motor_manager, joints_map)
        self.calibrate = calibarte

        self._motor_multiplier = {}
        self._init_status_mapping = {}
        # {motor id, {joint_angle, motor angle}}
        self.reset()
        # import time
        # cmd = {}
        # for i in range(1, 11):
        #     cmd[i] = 0
        # cmd[1] = math.pi / 12
        # cmd[6] = math.pi / 12
        # ts_begin = time.time()
        #self.set_cmd(cmd)
        # while 1:
        #     cur_states = self.get_status()
        #     for i in cur_states.keys():
        #         pos, vel = cur_states[i]
        #         print(f"motor id={i}, deg={radian_to_deg(pos)}")
        #     if abs(cur_states[5][0] - cmd[5]) < 0.01:
        #         ts_end = time.time()
        #         print(f"gap={ts_end-ts_begin:.3f}")
        #         break

    def generate_joint_map(self):
        joint_map = {}
        # left_hip_pitch
        left_hip_pitch = RevoluteJoint(name="left_hip_pitch",
                                       child="left_hip_pitch",
                                       parent="base_link",
                                       actuator=self.motor_manager.add_motor(1),
                                       lower_limit=deg_to_radian(-15),
                                       upper_limit=deg_to_radian(15))

        joint_map[left_hip_pitch.id] = left_hip_pitch
        self._motor_multiplier[left_hip_pitch.id] = 1
        # left_hip_roll
        left_hip_roll = RevoluteJoint(name="left_hip_roll",
                                      child="left_hip_roll",
                                      parent="left_hip_pitch",
                                      actuator=self.motor_manager.add_motor(2),
                                      lower_limit=deg_to_radian(-15),
                                      upper_limit=deg_to_radian(15))

        joint_map[left_hip_roll.id] = left_hip_roll
        self._motor_multiplier[left_hip_roll.id] = -1
        # left_hip_yaw
        left_hip_yaw = RevoluteJoint(name="left_hip_yaw",
                                     child="left_thigh",
                                     parent="left_hip_roll",
                                     actuator=self.motor_manager.add_motor(3),
                                     lower_limit=deg_to_radian(-30),
                                     upper_limit=deg_to_radian(30))

        joint_map[left_hip_yaw.id] = left_hip_yaw
        self._motor_multiplier[left_hip_yaw.id] = 1
        # left_knee
        left_knee = RevoluteJoint(name="left_knee",
                                  child="left_calf",
                                  parent="left_thigh",
                                  actuator=self.motor_manager.add_motor(4),
                                  lower_limit=deg_to_radian(-60),
                                  upper_limit=deg_to_radian(60))

        joint_map[left_knee.id] = left_knee
        self._motor_multiplier[left_knee.id] = -1
        # left_ankle
        left_ankle = RevoluteJoint(name="left_ankle",
                                   child="left_ankle",
                                   parent="left_calf",
                                   actuator=self.motor_manager.add_motor(5),
                                   lower_limit=deg_to_radian(-60),
                                   upper_limit=deg_to_radian(60))

        joint_map[left_ankle.id] = left_ankle
        self._motor_multiplier[left_ankle.id] = -1
        # right_hip_pitch
        right_hip_pitch = RevoluteJoint(
            name="right_hip_pitch",
            child="right_hip_pitch",
            parent="base_link",
            actuator=self.motor_manager.add_motor(6),
            lower_limit=deg_to_radian(-15),
            upper_limit=deg_to_radian(15))

        joint_map[right_hip_pitch.id] = right_hip_pitch
        self._motor_multiplier[right_hip_pitch.id] = 1
        # right_hip_roll
        right_hip_roll = RevoluteJoint(name="right_hip_roll",
                                       child="right_hip_roll",
                                       parent="right_hip_pitch",
                                       actuator=self.motor_manager.add_motor(7),
                                       lower_limit=deg_to_radian(-15),
                                       upper_limit=deg_to_radian(15))

        joint_map[right_hip_roll.id] = right_hip_roll
        self._motor_multiplier[right_hip_roll.id] = 1
        # right_hip_yaw
        right_hip_yaw = RevoluteJoint(name="right_hip_yaw",
                                      child="right_thigh",
                                      parent="right_hip_roll",
                                      actuator=self.motor_manager.add_motor(8),
                                      lower_limit=deg_to_radian(-30),
                                      upper_limit=deg_to_radian(30))

        joint_map[right_hip_yaw.id] = right_hip_yaw
        self._motor_multiplier[right_hip_yaw.id] = 1
        # right_knee
        right_knee = RevoluteJoint(name="right_knee",
                                   child="right_calf",
                                   parent="right_thigh",
                                   actuator=self.motor_manager.add_motor(9),
                                   lower_limit=deg_to_radian(-60),
                                   upper_limit=deg_to_radian(60))

        joint_map[right_knee.id] = right_knee
        self._motor_multiplier[right_knee.id] = 1
        # right_ankle
        right_ankle = RevoluteJoint(name="right_ankle",
                                    child="right_ankle",
                                    parent="right_calf",
                                    actuator=self.motor_manager.add_motor(10),
                                    lower_limit=deg_to_radian(-60),
                                    upper_limit=deg_to_radian(60))

        joint_map[right_ankle.id] = right_ankle
        self._motor_multiplier[right_ankle.id] = 1

        return joint_map

    def get_states(self):
        joint_status = {}
        motor_status = self.motor_manager.get_states()
        for id in motor_status.keys():
            motor_pos, motor_vel = motor_status[id]
            init_pos, init_motor_pos = self._init_status_mapping[id]
            joint_status[id] = (
                (motor_pos - init_motor_pos) * self._motor_multiplier[id] +
                init_pos, motor_vel * self._motor_multiplier[id])

        return joint_status

    def record_states(self, states):
        # serialize
        filename = os.path.join(project_path, self.config_file)
        print(f"record: {states}")
        serializable_state = {
            str(id): [pos, vel] for id, (pos, vel) in states.items()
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
            for id_str, values in loaded.items():
                id = int(id_str)
                pos, vel = values
                print(f"motor {id}, pos={pos}, vel={vel}")
                motor_cmd[id] = (pos, 240)
                self._init_status_mapping[id] = (0, pos)
            self.motor_manager.set_cmd(motor_cmd)

    def set_cmd(self, cmd):
        valid_cmd = {}
        for id, pos in cmd.items():
            init_pos, init_motor_pos = self._init_status_mapping[id]
            joint = self.config.joint_map[id]
            clamped_pos = max(joint.lower_limit, min(cmd[id],
                                                     joint.upper_limit))
            print(f"motor {id}, clamp pos={clamped_pos}")
            valid_cmd[id] = (
                (clamped_pos - init_pos) * self._motor_multiplier[id] +
                init_motor_pos, 500)

        self.motor_manager.set_cmd(valid_cmd)


class RobotPlugin:

    def __init__(self, robot):
        self._robot = robot

    def create_ui(self, gui):
        window = gui.Window("Robot")
        Inspector.create_ui(self._robot, window)


# Default settings
BAUDRATE = 1000000
DEVICENAME = 'COM5'  # Change as needed


def main():
    parser = argparse.ArgumentParser(description='Run riolu.')
    parser.add_argument('--baudrate',
                        type=int,
                        default=BAUDRATE,
                        help='Baudrate (default: 1000000)')
    parser.add_argument('--device',
                        type=str,
                        default=DEVICENAME,
                        help='Device name (default: COM5)')
    parser.add_argument('--calibrate',
                        type=bool,
                        default=False,
                        help='Calibrate robot initial state')
    parser.add_argument('--reset', type=bool, default=False, help='Reset robot')
    args = parser.parse_args()

    manager = FeetechSTServoManager(args.device, args.baudrate)

    riolu = Riolu(name="riolu", motor_manager=manager, calibrate=args.calibrate)
    # no need to run server, we just want to reset
    if args.reset:
        return

    # controller = WholeBodyController(
    #     "RL-controller", riolu,
    #     os.path.join(project_path,
    #                  'assets/motion_data_walk_synthetic_knee_driven.pt'))
    controller = RLWholeBodyController(
        "RL-controller", riolu, project_path,
        Config(os.path.join(project_path, 'assets/riolu.yaml')))
    observer = Observer("observer", riolu)

    server = RioluServer("riolu server",
                         RobotExecutor(riolu, observer, controller))

    server.add_plugin(RobotPlugin(robot=riolu))
    server.run()


if __name__ == '__main__':
    main()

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
from engine.ui_element.window import Window
from engine.ui_element.text import Text
from engine.ui_element.widget import Widget

project_path = os.path.abspath(os.path.dirname(__file__))


class Riolu(PhysRobot):

    init_states_mapping = ParamField(default={}, require=True, ui="Dict")
    # TODO: set to radio when support
    calibrate = ParamField(default=False, ui="Text")
    # TODO: set to dialog when support
    config_file = ParamField(default="assets/riolu_state.json", ui="Text")

    def __init__(self, name, motor_manager, calibrate=False, test_motor=False):
        # TODO: key should be changed to RevoluteJoint
        self._motor_multiplier = {}
        joints_map = self.generate_joint_map(motor_manager)

        super().__init__(name, motor_manager, joints_map)
        self.calibrate = calibrate
        self.init_states_mapping = {}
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
        # left_hip_pitch
        left_hip_pitch = RevoluteJoint(name="left_hip_pitch",
                                       child="left_hip_pitch",
                                       parent="base_link",
                                       actuator=motor_manager.add_motor(1),
                                       lower_limit=deg_to_radian(-15),
                                       upper_limit=deg_to_radian(15))

        joint_map[1] = left_hip_pitch
        self._motor_multiplier[1] = 1
        # left_hip_roll
        left_hip_roll = RevoluteJoint(name="left_hip_roll",
                                      child="left_hip_roll",
                                      parent="left_hip_pitch",
                                      actuator=motor_manager.add_motor(2),
                                      lower_limit=deg_to_radian(-15),
                                      upper_limit=deg_to_radian(15))

        joint_map[2] = left_hip_roll
        self._motor_multiplier[2] = -1
        # left_hip_yaw
        left_hip_yaw = RevoluteJoint(name="left_hip_yaw",
                                     child="left_thigh",
                                     parent="left_hip_roll",
                                     actuator=motor_manager.add_motor(3),
                                     lower_limit=deg_to_radian(-30),
                                     upper_limit=deg_to_radian(30))

        joint_map[3] = left_hip_yaw
        self._motor_multiplier[3] = 1
        # left_knee
        left_knee = RevoluteJoint(name="left_knee",
                                  child="left_calf",
                                  parent="left_thigh",
                                  actuator=motor_manager.add_motor(4),
                                  lower_limit=deg_to_radian(-60),
                                  upper_limit=deg_to_radian(60))

        joint_map[4] = left_knee
        self._motor_multiplier[4] = -1
        # left_ankle
        left_ankle = RevoluteJoint(name="left_ankle",
                                   child="left_ankle",
                                   parent="left_calf",
                                   actuator=motor_manager.add_motor(5),
                                   lower_limit=deg_to_radian(-60),
                                   upper_limit=deg_to_radian(60))

        joint_map[5] = left_ankle
        self._motor_multiplier[5] = -1
        # right_hip_pitch
        right_hip_pitch = RevoluteJoint(name="right_hip_pitch",
                                        child="right_hip_pitch",
                                        parent="base_link",
                                        actuator=motor_manager.add_motor(6),
                                        lower_limit=deg_to_radian(-15),
                                        upper_limit=deg_to_radian(15))

        joint_map[6] = right_hip_pitch
        self._motor_multiplier[6] = 1
        # right_hip_roll
        right_hip_roll = RevoluteJoint(name="right_hip_roll",
                                       child="right_hip_roll",
                                       parent="right_hip_pitch",
                                       actuator=motor_manager.add_motor(7),
                                       lower_limit=deg_to_radian(-15),
                                       upper_limit=deg_to_radian(15))

        joint_map[7] = right_hip_roll
        self._motor_multiplier[7] = 1
        # right_hip_yaw
        right_hip_yaw = RevoluteJoint(name="right_hip_yaw",
                                      child="right_thigh",
                                      parent="right_hip_roll",
                                      actuator=motor_manager.add_motor(8),
                                      lower_limit=deg_to_radian(-30),
                                      upper_limit=deg_to_radian(30))

        joint_map[8] = right_hip_yaw
        self._motor_multiplier[8] = 1
        # right_knee
        right_knee = RevoluteJoint(name="right_knee",
                                   child="right_calf",
                                   parent="right_thigh",
                                   actuator=motor_manager.add_motor(9),
                                   lower_limit=deg_to_radian(-60),
                                   upper_limit=deg_to_radian(60))

        joint_map[9] = right_knee
        self._motor_multiplier[9] = 1
        # right_ankle
        right_ankle = RevoluteJoint(name="right_ankle",
                                    child="right_ankle",
                                    parent="right_calf",
                                    actuator=motor_manager.add_motor(10),
                                    lower_limit=deg_to_radian(-60),
                                    upper_limit=deg_to_radian(60))

        joint_map[10] = right_ankle
        self._motor_multiplier[10] = 1

        return joint_map

    def get_states(self):
        joint_states = {}
        motor_states = self.motor_manager.get_states()
        for id in motor_states.keys():
            motor_pos, motor_vel = motor_states[id]
            init_pos, init_motor_pos = self.init_states_mapping[id]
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

    def set_cmd(self, cmd):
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


class RobotPlugin:

    def __init__(self, robot):
        self._robot = robot

    def create_ui(self, gui):
        window = gui.Window(name="Robot")
        Inspector.create_ui(self._robot, gui, window)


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
    parser.add_argument('--test_motor',
                        type=bool,
                        default=False,
                        help='Reset robot')
    args = parser.parse_args()

    manager = FeetechSTServoManager(args.device, args.baudrate)

    riolu = Riolu(name="riolu",
                  motor_manager=manager,
                  calibrate=args.calibrate,
                  test_motor=args.test_motor)
    # no need to run server, we just want to reset
    if args.reset or args.test_motor:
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

import sys
import os
import argparse
import math
import json

from examples.riolu.server import RobotExecutor, RioluServer
from device.feetech.st_servo import FeetechSTServo, FeetechSTServoManager, STS_MOVING_SPEED
from engine.robotics.observer import Observer
from examples.riolu.wbc import WholeBodyController, RLWholeBodyController, Config
from engine.robotics.robot import PhysRobot, RobotConfig
from engine.robotics.joint import RevoluteJoint, deg_to_radian, radian_to_deg

project_path = os.path.abspath(os.path.dirname(__file__))


class Riolu(PhysRobot):

    def __init__(self, motor_manager, calibrate=False) -> None:
        # TODO: key should be changed to RevoluteJoint
        self._manager = motor_manager
        self._motor_multiplier = {}
        config = RobotConfig(self._joint_map())
        super().__init__(config)

        self._calibrate_mode = calibrate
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

    def _joint_map(self):
        joint_map = {}
        # left_hip_pitch
        left_hip_pitch = RevoluteJoint(name="left_hip_pitch",
                                       child="left_hip_pitch",
                                       parent="base_link",
                                       id=1,
                                       lower_limit=deg_to_radian(-15),
                                       upper_limit=deg_to_radian(15))
        left_hip_pitch.actuator = self._manager.add_motor(left_hip_pitch.id)
        joint_map[left_hip_pitch.id] = left_hip_pitch
        self._motor_multiplier[left_hip_pitch.id] = 1
        # left_hip_roll
        left_hip_roll = RevoluteJoint(name="left_hip_roll",
                                      child="left_hip_roll",
                                      parent="left_hip_pitch",
                                      id=2,
                                      lower_limit=deg_to_radian(-15),
                                      upper_limit=deg_to_radian(15))
        left_hip_roll.actuator = self._manager.add_motor(left_hip_roll.id)
        joint_map[left_hip_roll.id] = left_hip_roll
        self._motor_multiplier[left_hip_roll.id] = -1
        # left_hip_yaw
        left_hip_yaw = RevoluteJoint(name="left_hip_yaw",
                                     child="left_thigh",
                                     parent="left_hip_roll",
                                     id=3,
                                     lower_limit=deg_to_radian(-30),
                                     upper_limit=deg_to_radian(30))
        left_hip_yaw.actuator = self._manager.add_motor(left_hip_yaw.id)
        joint_map[left_hip_yaw.id] = left_hip_yaw
        self._motor_multiplier[left_hip_yaw.id] = 1
        # left_knee
        left_knee = RevoluteJoint(name="left_knee",
                                  child="left_calf",
                                  parent="left_thigh",
                                  id=4,
                                  lower_limit=deg_to_radian(-60),
                                  upper_limit=deg_to_radian(60))
        left_knee.actuator = self._manager.add_motor(left_knee.id)
        joint_map[left_knee.id] = left_knee
        self._motor_multiplier[left_knee.id] = -1
        # left_ankle
        left_ankle = RevoluteJoint(name="left_ankle",
                                   child="left_ankle",
                                   parent="left_calf",
                                   id=5,
                                   lower_limit=deg_to_radian(-60),
                                   upper_limit=deg_to_radian(60))
        left_ankle.actuator = self._manager.add_motor(left_ankle.id)
        joint_map[left_ankle.id] = left_ankle
        self._motor_multiplier[left_ankle.id] = -1
        # right_hip_pitch
        right_hip_pitch = RevoluteJoint(name="right_hip_pitch",
                                        child="right_hip_pitch",
                                        parent="base_link",
                                        id=6,
                                        lower_limit=deg_to_radian(-15),
                                        upper_limit=deg_to_radian(15))
        right_hip_pitch.actuator = self._manager.add_motor(right_hip_pitch.id)
        joint_map[right_hip_pitch.id] = right_hip_pitch
        self._motor_multiplier[right_hip_pitch.id] = 1
        # right_hip_roll
        right_hip_roll = RevoluteJoint(name="right_hip_roll",
                                       child="right_hip_roll",
                                       parent="right_hip_pitch",
                                       id=7,
                                       lower_limit=deg_to_radian(-15),
                                       upper_limit=deg_to_radian(15))
        right_hip_roll.actuator = self._manager.add_motor(right_hip_roll.id)
        joint_map[right_hip_roll.id] = right_hip_roll
        self._motor_multiplier[right_hip_roll.id] = 1
        # right_hip_yaw
        right_hip_yaw = RevoluteJoint(name="right_hip_yaw",
                                      child="right_thigh",
                                      parent="right_hip_roll",
                                      id=8,
                                      lower_limit=deg_to_radian(-30),
                                      upper_limit=deg_to_radian(30))
        right_hip_yaw.actuator = self._manager.add_motor(right_hip_yaw.id)
        joint_map[right_hip_yaw.id] = right_hip_yaw
        self._motor_multiplier[right_hip_yaw.id] = 1
        # right_knee
        right_knee = RevoluteJoint(name="right_knee",
                                   child="right_calf",
                                   parent="right_thigh",
                                   id=9,
                                   lower_limit=deg_to_radian(-60),
                                   upper_limit=deg_to_radian(60))
        right_knee.actuator = self._manager.add_motor(right_knee.id)
        joint_map[right_knee.id] = right_knee
        self._motor_multiplier[right_knee.id] = 1
        # right_ankle
        right_ankle = RevoluteJoint(name="right_ankle",
                                    child="right_ankle",
                                    parent="right_calf",
                                    id=10,
                                    lower_limit=deg_to_radian(-60),
                                    upper_limit=deg_to_radian(60))
        right_ankle.actuator = self._manager.add_motor(right_ankle.id)
        joint_map[right_ankle.id] = right_ankle
        self._motor_multiplier[right_ankle.id] = 1

        return joint_map

    def get_status(self):
        joint_status = {}
        motor_status = self._manager.get_status()
        for id in motor_status.keys():
            motor_pos, motor_vel = motor_status[id]
            init_pos, init_motor_pos = self._init_status_mapping[id]
            joint_status[id] = (
                (motor_pos - init_motor_pos) * self._motor_multiplier[id] +
                init_pos, motor_vel * self._motor_multiplier[id])

        return joint_status

    def is_calibrate(self):
        return self._calibrate_mode

    def record_state(self, state):
        # serialize
        filename = os.path.join(project_path, "assets/riolu_state.json")
        print(f"record: {state}")
        serializable_state = {
            str(id): [pos, vel] for id, (pos, vel) in state.items()
        }
        with open(filename, "w") as f:
            json.dump(serializable_state, f, indent=2)
        print(f"Motor state saved to {filename}")

    def reset(self):
        if self._calibrate_mode:
            print(f"Prepare calibrating:")
            return
        filename = os.path.join(project_path, "assets/riolu_state.json")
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
            self._manager.set_cmd(motor_cmd)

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

        self._manager.set_cmd(valid_cmd)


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

    riolu = Riolu(manager, args.calibrate)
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
    server.run()


if __name__ == '__main__':
    main()

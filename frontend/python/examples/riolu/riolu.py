import sys
import os
import argparse
import torch

from examples.riolu.server import RobotExecutor, RioluServer
from device.feetech.st_servo import FeetechSTServoManager
from observer import Observer
from controller import Controller
from robot import PhysRobot, RobotConfig
from joint import RevoluteJoint, deg_to_radian


class Riolu(PhysRobot):

    def __init__(self, motor_manager) -> None:
        # TODO: key should be changed to RevoluteJoint
        self._manager = motor_manager
        config = RobotConfig(self._joint_map())
        super().__init__(config)
        # {motor id, {joint_angle, motor angle}}
        self._init_status_mapping = self._generate_joint_motor_mapping()

    def _joint_map(self):
        joint_map = {}
        # left_hip_pitch
        left_hip_pitch = RevoluteJoint(name="left_hip_pitch",
                                       child="left_hip_pitch",
                                       parent="base_link",
                                       id=1,
                                       lower_limit=deg_to_radian(-20),
                                       upper_limit=deg_to_radian(20))
        left_hip_pitch.actuator = self._manager.add_motor(left_hip_pitch.id)
        joint_map[left_hip_pitch.id] = left_hip_pitch
        # left_hip_roll
        left_hip_roll = RevoluteJoint(name="left_hip_roll",
                                      child="left_hip_roll",
                                      parent="left_hip_pitch",
                                      id=2,
                                      lower_limit=deg_to_radian(-20),
                                      upper_limit=deg_to_radian(20))
        left_hip_roll.actuator = self._manager.add_motor(left_hip_roll.id)
        joint_map[left_hip_roll.id] = left_hip_roll
        # left_hip_yaw
        left_hip_yaw = RevoluteJoint(name="left_hip_yaw",
                                     child="left_thigh",
                                     parent="left_hip_roll",
                                     id=3,
                                     lower_limit=deg_to_radian(-30),
                                     upper_limit=deg_to_radian(30))
        left_hip_yaw.actuator = self._manager.add_motor(left_hip_yaw.id)
        joint_map[left_hip_yaw.id] = left_hip_yaw
        # left_knee
        left_knee = RevoluteJoint(name="left_knee",
                                  child="left_calf",
                                  parent="left_thigh",
                                  id=4,
                                  lower_limit=deg_to_radian(-60),
                                  upper_limit=deg_to_radian(60))
        left_knee.actuator = self._manager.add_motor(left_knee.id)
        joint_map[left_knee.id] = left_knee
        # left_ankle
        left_ankle = RevoluteJoint(name="left_ankle",
                                   child="left_ankle",
                                   parent="left_calf",
                                   id=5,
                                   lower_limit=deg_to_radian(-60),
                                   upper_limit=deg_to_radian(60))
        left_ankle.actuator = self._manager.add_motor(left_ankle.id)
        joint_map[left_ankle.id] = left_ankle
        # right_hip_pitch
        right_hip_pitch = RevoluteJoint(name="right_hip_pitch",
                                        child="right_hip_pitch",
                                        parent="base_link",
                                        id=6,
                                        lower_limit=deg_to_radian(-20),
                                        upper_limit=deg_to_radian(20))
        right_hip_pitch.actuator = self._manager.add_motor(right_hip_pitch.id)
        joint_map[right_hip_pitch.id] = right_hip_pitch
        # right_hip_roll
        right_hip_roll = RevoluteJoint(name="right_hip_roll",
                                       child="right_hip_roll",
                                       parent="right_hip_pitch",
                                       id=7,
                                       lower_limit=deg_to_radian(-20),
                                       upper_limit=deg_to_radian(20))
        right_hip_roll.actuator = self._manager.add_motor(right_hip_roll.id)
        joint_map[right_hip_roll.id] = right_hip_roll
        # right_hip_yaw
        right_hip_yaw = RevoluteJoint(name="right_hip_yaw",
                                      child="right_thigh",
                                      parent="right_hip_roll",
                                      id=8,
                                      lower_limit=deg_to_radian(-30),
                                      upper_limit=deg_to_radian(30))
        right_hip_yaw.actuator = self._manager.add_motor(right_hip_yaw.id)
        joint_map[right_hip_yaw.id] = right_hip_yaw
        # right_knee
        right_knee = RevoluteJoint(name="right_knee",
                                   child="right_calf",
                                   parent="right_thigh",
                                   id=9,
                                   lower_limit=deg_to_radian(-60),
                                   upper_limit=deg_to_radian(60))
        right_knee.actuator = self._manager.add_motor(right_knee.id)
        joint_map[right_knee.id] = right_knee
        # right_ankle
        right_ankle = RevoluteJoint(name="right_ankle",
                                    child="right_ankle",
                                    parent="right_calf",
                                    id=10,
                                    lower_limit=deg_to_radian(-60),
                                    upper_limit=deg_to_radian(60))
        right_ankle.actuator = self._manager.add_motor(right_ankle.id)
        joint_map[right_ankle.id] = right_ankle

        return joint_map

    def get_status(self):
        joint_status = {}
        motor_status = self._manager.get_status()
        for id in motor_status.keys():
            motor_pos, motor_vel = motor_status[id]
            init_pos, init_motor_pos = self._init_status_mapping[id]
            joint_status[id] = (motor_pos - init_motor_pos + init_pos,
                                motor_vel)

        return joint_status

    def _generate_joint_motor_mapping(self):
        status_mapping = {}
        motor_status = self._manager.get_status()
        print(f"init state:")
        for id in motor_status.keys():
            pos, vel = motor_status[id]
            print(f"motor {id}, pos={pos}, vel={vel}")
            status_mapping[id] = (0, pos)
        return status_mapping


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
    args = parser.parse_args()

    manager = FeetechSTServoManager(args.device, args.baudrate)

    riolu = Riolu(manager)
    controller = Controller("RL-controller", manager)
    observer = Observer("observer", riolu)

    motion_data = torch.load(os.path.abspath(
        os.path.join(os.path.dirname(__file__),
                     'assets/motion_data_walk_synthetic.pt')),
                             map_location='cpu')
    print(f"shape={motion_data.shape}")
    for j in range(0, motion_data.shape[1]):
        print(f"motion seq={motion_data[0, j, 16:24]}")
    # server = RioluServer("riolu server")
    # server.add_robot_executor(RobotExecutor(riolu, observer, controller))
    # server.run()


if __name__ == '__main__':
    main()

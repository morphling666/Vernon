import sys
import os
import argparse

from examples.riolu.server import RioluServer


class Riolu(Robot):

    def __init__(self, freq, observer, controller) -> None:
        # TODO: key should be changed to RevoluteJoint
        config = RobotConfig(self._joint_map())
        super().__init__(config)
        self._freq = freq
        self._observer = observer
        self._controller = controller

    def _joint_map(self):
        manager = self._observer.manager
        joint_map = {}
        # left_hip_pitch
        left_hip_pitch = RevoluteJoint(name="left_hip_pitch",
                                       child="left_hip_pitch",
                                       parent="base_link",
                                       id=1,
                                       lower_limit=-20,
                                       upper_limit=20)
        left_hip_pitch.actuator = manager.add_motor(left_hip_pitch.id)
        joint_map[left_hip_pitch.id] = left_hip_pitch
        # left_hip_roll
        left_hip_roll = RevoluteJoint(name="left_hip_roll",
                                      child="left_hip_roll",
                                      parent="left_hip_pitch",
                                      id=2,
                                      lower_limit=-20,
                                      upper_limit=20)
        left_hip_roll.actuator = manager.add_motor(left_hip_roll.id)
        joint_map[left_hip_roll.id] = left_hip_roll
        # left_hip_yaw
        left_hip_yaw = RevoluteJoint(name="left_hip_yaw",
                                     child="left_thigh",
                                     parent="left_hip_roll",
                                     id=3,
                                     lower_limit=-30,
                                     upper_limit=30)
        left_hip_yaw.actuator = manager.add_motor(left_hip_yaw.id)
        joint_map[left_hip_yaw.id] = left_hip_yaw
        # left_knee
        left_knee = RevoluteJoint(name="left_knee",
                                  child="left_calf",
                                  parent="left_thigh",
                                  id=4,
                                  lower_limit=-60,
                                  upper_limit=60)
        left_knee.actuator = manager.add_motor(left_knee.id)
        joint_map[left_knee.id] = left_knee
        # left_ankle
        left_ankle = RevoluteJoint(name="left_ankle",
                                   child="left_ankle",
                                   parent="left_calf",
                                   id=5,
                                   lower_limit=-60,
                                   upper_limit=60)
        left_ankle.actuator = manager.add_motor(left_ankle.id)
        joint_map[left_ankle.id] = left_ankle
        # right_hip_pitch
        right_hip_pitch = RevoluteJoint(name="right_hip_pitch",
                                        child="right_hip_pitch",
                                        parent="base_link",
                                        id=6,
                                        lower_limit=-20,
                                        upper_limit=20)
        right_hip_pitch.actuator = manager.add_motor(right_hip_pitch.id)
        joint_map[right_hip_pitch.id] = right_hip_pitch
        # right_hip_roll
        right_hip_roll = RevoluteJoint(name="right_hip_roll",
                                       child="right_hip_roll",
                                       parent="right_hip_pitch",
                                       id=7,
                                       lower_limit=-20,
                                       upper_limit=20)
        right_hip_roll.actuator = manager.add_motor(right_hip_roll.id)
        joint_map[right_hip_roll.id] = right_hip_roll
        # right_hip_yaw
        right_hip_yaw = RevoluteJoint(name="right_hip_yaw",
                                      child="right_thigh",
                                      parent="right_hip_roll",
                                      id=8,
                                      lower_limit=-30,
                                      upper_limit=30)
        right_hip_yaw.actuator = manager.add_motor(right_hip_yaw.id)
        joint_map[right_hip_yaw.id] = right_hip_yaw
        # right_knee
        right_knee = RevoluteJoint(name="right_knee",
                                   child="right_calf",
                                   parent="right_thigh",
                                   id=9,
                                   lower_limit=-60,
                                   upper_limit=60)
        right_knee.actuator = manager.add_motor(right_knee.id)
        joint_map[right_knee.id] = right_knee
        # right_ankle
        right_ankle = RevoluteJoint(name="right_ankle",
                                    child="right_ankle",
                                    parent="right_calf",
                                    id=10,
                                    lower_limit=-60,
                                    upper_limit=60)
        right_ankle.actuator = manager.add_motor(right_ankle.id)
        joint_map[right_ankle.id] = right_ankle

        return joint_map

    def fixed_update(self):
        status = self._observer.get_status()
        self._controller.step(status)

    def update(self):
        status = self._observer.get_status()
        # do something


# Default settings
BAUDRATE = 1000000
DEVICENAME = 'COM5'  # Change as needed
FULL_ROTATION_VALUE = 4095
STS_MOVING_SPEED = 2400  # STServo moving speed
STS_MOVING_ACC = 50  # STServo moving acc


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

    # port_handler = PortHandler(args.device)
    # packet_handler = sts(port_handler)

    # joint_map = {}
    # manager = FeetechSTServoManager(packet_handler)

    # controller = Controller("RL-controller", manager)
    # observer = Observer("observer", manager)
    # freq = 20
    # riolu = Riolu(freq, observer, controller)
    server = RioluServer("riolu server")
    # server.add_robot(riolu)
    server.run()


if __name__ == '__main__':
    main()

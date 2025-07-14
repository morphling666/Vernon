import sys
import os
import argparse
from dataclasses import dataclass
from enum import Enum
from feetech.STservo_sdk import *


class Actuator:

    def __init__(self) -> None:
        self.control_modes = 0
        pass

    def get_status(self):
        pass


class ActuatorManager:

    def __init__(self) -> None:
        self.control_modes = 0
        pass

    def get_status(self):
        pass


# ST serise motor
class FeetechSTServo(Actuator):

    def __init__(self, packet_handler, motor_id: int) -> None:
        self.control_modes = 0
        self._packet_handler = packet_handler
        self._id = motor_id
        self.current_pos = 0
        self.current_speed = 0
        self.acc = 50

    def get_status(self):
        sts_present_position, sts_present_speed, sts_comm_result, sts_error = self.packet_handler.ReadPosSpeed(
            self.motor_id)
        if sts_comm_result != COMM_SUCCESS:
            print(self.packet_handler.getTxRxResult(sts_comm_result))
        else:
            print("[ID:%03d] PresPos:%d PresSpd:%d" %
                  (STS_ID, sts_present_position, sts_present_speed))
        if sts_error != 0:
            print(self.packet_handler.getRxPacketError(sts_error))
        return self.current_pos, self.current_speed

    def set_cmd(self, pos, speed):
        sts_comm_result, sts_error = self.packet_handler.WritePosEx(
            self.motor_id, pos, speed, self.acc)
        if sts_comm_result != COMM_SUCCESS:
            print("%s" % self.packet_handler.getTxRxResult(sts_comm_result))
        if sts_error != 0:
            print("%s" % self.packet_handler.getRxPacketError(sts_error))


class FeetechSTServoManager(ActuatorManager):

    def __init__(self, packet_handler):
        self._packet_handler = packet_handler
        self._motors = {}

    def add_motor(self, motor_id: int) -> FeetechSTServo:
        self._motors[motor_id] = FeetechSTServo(self._packet_handler)
        return self._motors[motor_id]

    def get_status(self):
        status = {}
        groupSyncRead = GroupSyncRead(self._packet_handler,
                                      STS_PRESENT_POSITION_L, 4)

        for sts_id in self._motors.keys():
            # Add parameter storage for STServo#1~10 present position value
            sts_addparam_result = groupSyncRead.addParam(sts_id)
            if sts_addparam_result != True:
                print("[ID:%03d] groupSyncRead addparam failed" % sts_id)

        sts_comm_result = groupSyncRead.txRxPacket()
        if sts_comm_result != COMM_SUCCESS:
            print("%s" % self._packet_handler.getTxRxResult(sts_comm_result))

        for sts_id in self._motors.keys():
            # Check if groupsyncread data of STServo#1~10 is available
            sts_data_result, sts_error = groupSyncRead.isAvailable(
                scs_id, STS_PRESENT_POSITION_L, 4)
            if sts_data_result == True:
                # Get STServo#scs_id present position value
                sts_present_position = groupSyncRead.getData(
                    sts_id, STS_PRESENT_POSITION_L, 2)
                sts_present_speed = groupSyncRead.getData(
                    sts_id, STS_PRESENT_SPEED_L, 2)
                status[sts_id] = sts_present_position, sts_present_speed
                print("[ID:%03d] PresPos:%d PresSpd:%d" %
                      (sts_id, sts_present_position,
                       self._packet_handler.sts_tohost(sts_present_speed, 15)))
            else:
                print("[ID:%03d] groupSyncRead getdata failed" % sts_id)
                continue
            if sts_error != 0:
                print("%s" % self._packet_handler.getRxPacketError(sts_error))
        groupSyncRead.clearParam()

        return status

    def set_cmd(self, cmd_dict: dict):
        for sts_id in self._motors.keys():
            sts_position, sts_speed = cmd_dict[sts_id]
            # Add STServo#1~10 goal position\moving speed\moving accc value to the Syncwrite parameter storage
            sts_addparam_result = self._packet_handler.SyncWritePosEx(
                sts_id, sts_position, sts_speed, STS_MOVING_ACC)
            if sts_addparam_result != True:
                print("[ID:%03d] groupSyncWrite addparam failed" % sts_id)

        # Syncwrite goal position
        sts_comm_result = self._packet_handler.groupSyncWrite.txPacket()
        if sts_comm_result != COMM_SUCCESS:
            print("%s" % self._packet_handler.getTxRxResult(sts_comm_result))

        # Clear syncwrite parameter storage
        self._packet_handler.groupSyncWrite.clearParam()


class RobotConfig:

    def __init__(self, joint_map: dict) -> None:
        self.joint_map = joint_map


class Robot:

    def __init__(self, config: RobotConfig) -> None:
        self.config = config

    def calibrate(self):
        joint_map = self.config.joint_map
        for name in joint_map.keys():
            joint_map[name].actuator.get_status()

    def set_cmd(self, cmd):
        joint_map = self.config.joint_map
        for name in joint_map.keys():
            joint_map[name].actuator.set_cmd(cmd.pos, cmd.speed)

    def get_status(self):
        joint_map = self.config.joint_map
        for name in joint_map.keys():
            joint_map[name].actuator.get_status()

    def reset(self):
        joint_map = self.config.joint_map
        for name in joint_map.keys():
            joint_map[name].actuator.set_cmd(joint_map[name].pos,
                                             joint_map[name].speed)


class JointKind(Enum):
    Continuous = 0
    Revolute = 1
    Prismatic = 2
    Fixed = 3


@dataclass
class Joint:
    name: str = ""
    kind: JointKind = JointKind.Fixed
    dof: int = 0
    child_link: str = ""
    parent_link: str = ""
    id: int = -1
    actuator = None


class ContinuousJoint(Joint):

    def __init__(self, name, child, parent, id):
        super().__init__(name=name,
                         kind=JointKind.Continuous,
                         child_link=child,
                         parent_link=parent,
                         dof=1,
                         id=id)
        self.reset_value = 0


class PrismaticJoint(Joint):

    def __init__(self, name, child, parent, id):
        super().__init__(name=name,
                         kind=JointKind.Prismatic,
                         child_link=child,
                         parent_link=parent,
                         dof=1,
                         id=id)
        self.reset_value = 0


class RevoluteJoint(ContinuousJoint):

    def __init__(self,
                 name,
                 child,
                 parent,
                 id,
                 lower_limit=float('-inf'),
                 upper_limit=float('inf')):
        super().__init__(name, child, parent, id)
        self.kind = JointKind.Revolute
        self.upper_limit = upper_limit
        self.lower_limit = lower_limit


class Controller:

    def __init__(self, name, manager) -> None:
        self._name = name
        self._manager = manager
        self._model = None

    def step(self, status):
        cmd = self._model.inference(status)
        self._manager.set_cmd(cmd)


class Observer:

    def __init__(self, name, manager) -> None:
        self._name = name
        self._manager = manager

    def get_status(self):
        return self._manager.get_status()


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


class Application:

    def __init__(self, name) -> None:
        self.name = name
        # cpp impl
        self.impl = None

    def add_robot(self, robot):
        # add to system
        self.impl.add_system()

    def run(self):
        self.impl.run()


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

    port_handler = PortHandler(args.device)
    packet_handler = sts(port_handler)

    joint_map = {}
    manager = FeetechSTServoManager(packet_handler)

    controller = Controller("RL-controller", manager)
    observer = Observer("observer", manager)
    freq = 20
    riolu = Riolu(freq, observer, controller)
    app = Application("Pokemon")
    app.add_robot(riolu)
    app.run()


if __name__ == '__main__':
    main()

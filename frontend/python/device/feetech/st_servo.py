from actuator import Actuator, ActuatorManager
from device.feetech.STservo_sdk import *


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

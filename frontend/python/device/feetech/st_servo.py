import math
from shlex import join
from engine.robotics.actuator import Actuator, ActuatorManager
from engine.serializer import ParamField
from device.feetech.STservo_sdk import *

FULL_ROTATION_VALUE = 4095
MAX_TARGET_POS = 32766
STS_MOVING_SPEED = 2400  # STServo moving speed
STS_MOVING_ACC = 50  # STServo moving acc

# Speed conversion constants
# Assuming the raw speed value represents RPM (Revolutions Per Minute)
# You may need to adjust this based on your specific servo model documentation
RPM_TO_RAD_PER_SEC = 2 * math.pi / 60  # Convert RPM to radian per second


# ST serise motor
class FeetechSTServo(Actuator):
    motor_id = ParamField(default=1, require=True, ui="Text")
    current_pos = ParamField(default=0, require=True, ui="Text")
    current_speed = ParamField(default=0, require=True, ui="Text")

    def __init__(self, motor_id: int, reverse=False) -> None:
        self.motor_id = motor_id
        # motor axis if align with joint axis, multiplier equals to 1, otherwise -1
        self.multiplier = -1 if reverse else 1
        self.current_pos = 0
        self.current_speed = 0

    def update_state(self, motor_pos, motor_speed):
        self.current_pos = motor_pos
        self.current_speed = motor_speed

    @staticmethod
    def pos_to_radian(pos):
        return 2 * math.pi * pos / FULL_ROTATION_VALUE

    @staticmethod
    def radian_to_pos(radian):
        return int((radian / (2 * math.pi)) * FULL_ROTATION_VALUE)

    @staticmethod
    def pos_to_deg(pos):
        return 360 * pos / FULL_ROTATION_VALUE

    @staticmethod
    def deg_to_pos(deg):
        return int((deg / 360) * FULL_ROTATION_VALUE)

    @staticmethod
    def speed_to_rad_per_sec(raw_speed):
        """
        Convert raw speed value to radian per second.
        
        Args:
            raw_speed: Raw speed value from servo (after sts_tohost conversion)
            
        Returns:
            float: Speed in radian per second
        """
        # Convert raw speed to RPM, then to radian per second
        rpm = raw_speed  # Assuming raw_speed is already in RPM
        step_per_second = raw_speed
        return (2 * math.pi) * step_per_second / FULL_ROTATION_VALUE
        # return rpm * RPM_TO_RAD_PER_SEC

    @staticmethod
    def rad_per_sec_to_speed(rad_per_sec):
        """
        Convert radian per second to raw speed value for servo commands.
        
        Args:
            rad_per_sec: Speed in radian per second
            
        Returns:
            int: Raw speed value for servo commands
        """
        # Convert radian per second to RPM
        rpm = rad_per_sec / RPM_TO_RAD_PER_SEC
        return int(rpm)

    @staticmethod
    def speed_to_rpm(raw_speed):
        """
        Convert raw speed value to RPM.
        
        Args:
            raw_speed: Raw speed value from servo (after sts_tohost conversion)
            
        Returns:
            float: Speed in RPM
        """
        return raw_speed  # Assuming raw_speed is already in RPM

    @staticmethod
    def speed_to_deg_per_sec(raw_speed):
        """
        Convert raw speed value to degrees per second.
        
        Args:
            raw_speed: Raw speed value from servo (after sts_tohost conversion)
            
        Returns:
            float: Speed in degrees per second
        """
        rpm = raw_speed
        return rpm * 360 / 60  # Convert RPM to degrees per second


class FeetechSTServoManager(ActuatorManager):
    # TODO: change to dropdown when support
    device = ParamField(default=None, require=True, ui="Text")
    baudrate = ParamField(default=0, require=True, ui="Text")

    def __init__(self, device, baudrate):
        self._port_handler = PortHandler(device)
        # TODO: support other series(SCSCL/STS)
        self._packet_handler = sts(self._port_handler)
        # Open port
        if self._port_handler.openPort():
            print("Succeeded to open the port")
        else:
            print("Failed to open the port")
            quit()

        # Set port baudrate
        if self._port_handler.setBaudRate(baudrate):
            print("Succeeded to change the baudrate")
        else:
            print("Failed to change the baudrate")
            quit()
        self.device = device
        self.baudrate = baudrate
        # 8kg.cm/A
        self.Kt = 0.08
        self._motors = {}

    def add_motor(self, id: int, reverse: bool = False) -> FeetechSTServo:
        self._motors[id] = FeetechSTServo(id, reverse)
        return self._motors[id]

    def get_states(self):
        states = {}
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
                sts_id, STS_PRESENT_POSITION_L, 4)
            if sts_data_result == True:
                # Get STServo#scs_id present position value
                sts_present_position = groupSyncRead.getData(
                    sts_id, STS_PRESENT_POSITION_L, 2)
                sts_present_speed = groupSyncRead.getData(
                    sts_id, STS_PRESENT_SPEED_L, 2)
                # Convert raw speed to signed value first, then to radian per second
                raw_speed = self._packet_handler.sts_tohost(
                    sts_present_speed, 15)

                states[sts_id] = sts_present_position, raw_speed
                print("[ID:%03d] PresPos:%d PresSpd:%d" %
                      (sts_id, sts_present_position, raw_speed))
            else:
                print("[ID:%03d] groupSyncRead getdata failed" % sts_id)
                continue
            if sts_error != 0:
                print("%s" % self._packet_handler.getRxPacketError(sts_error))
        groupSyncRead.clearParam()

        return states

    def get_forces(self):
        forces = {}
        groupSyncRead = GroupSyncRead(self._packet_handler,
                                      STS_PRESENT_CURRENT_L, 2)

        for sts_id in self._motors.keys():
            # Add parameter storage for STServo#1~10 present position value
            sts_addparam_result = groupSyncRead.addParam(sts_id)
            if sts_addparam_result != True:
                print("[ID:%03d] groupSyncRead addparam failed" % sts_id)

        sts_comm_result = groupSyncRead.txRxPacket()
        if sts_comm_result != COMM_SUCCESS:
            print("%s" % self._packet_handler.getTxRxResult(sts_comm_result))
        # 6.5mA
        current_unit = 0.0065
        gear_ratio = 345
        for sts_id in self._motors.keys():
            # Check if groupsyncread data of STServo#1~10 is available
            sts_data_result, sts_error = groupSyncRead.isAvailable(
                sts_id, STS_PRESENT_CURRENT_L, 2)
            if sts_data_result == True:
                # Get STServo#scs_id present position value
                sts_present_current = groupSyncRead.getData(
                    sts_id, STS_PRESENT_CURRENT_L, 2)

                forces[
                    sts_id] = sts_present_current * current_unit * gear_ratio * self.Kt
                print("[ID:%03d] PresCurrent:%d PreForce: %f" %
                      (sts_id, sts_present_current, forces[sts_id]))
            else:
                print("[ID:%03d] groupSyncRead getdata failed" % sts_id)
                continue
            if sts_error != 0:
                print("%s" % self._packet_handler.getRxPacketError(sts_error))
        groupSyncRead.clearParam()

        return forces

    def set_cmd(self, cmd_dict: dict):
        """Set motor level cmd"""
        for sts_id in self._motors.keys():
            motor_pos, motor_vel = cmd_dict[sts_id]
            motor_pos = max(-MAX_TARGET_POS, min(motor_pos, MAX_TARGET_POS))
            self._motors[sts_id].update_state(motor_pos, motor_vel)
            # Add STServo#1~10 goal position\moving speed\moving accc value to the Syncwrite parameter storage
            sts_addparam_result = self._packet_handler.SyncWritePosEx(
                sts_id, motor_pos, motor_vel, STS_MOVING_ACC)
            if sts_addparam_result != True:
                print("[ID:%03d] groupSyncWrite addparam failed" % sts_id)

        # Syncwrite goal position
        sts_comm_result = self._packet_handler.groupSyncWrite.txPacket()
        if sts_comm_result != COMM_SUCCESS:
            print("%s" % self._packet_handler.getTxRxResult(sts_comm_result))

        # Clear syncwrite parameter storage
        self._packet_handler.groupSyncWrite.clearParam()

    def __del__(self):
        # Destructor: close the port when the object is destroyed
        if hasattr(self, '_port_handler'):
            try:
                self._port_handler.closePort()
                print("Port closed in destructor.")
            except Exception as e:
                print(f"Error closing port in destructor: {e}")

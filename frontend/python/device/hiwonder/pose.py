import serial

from frontend.python.device.hiwonder.imu_usb.imu_usb import IMU


class PoseManager:

    def __init__(self, imu: IMU, gps=None):
        self._imu = imu
        self._gps = gps

    def get_pose(self):
        return self._imu.get_states()

# coding:UTF-8
# Version: V1.0.1
import serial
import numpy as np


class IMU:

    def __init__(self, port, baudrate):
        self._ser = serial.Serial(port, baudrate, timeout=0.5)
        if not self._ser.is_open:
            raise Exception(f"IMU failed open on {port} at baudrate {baudrate}")
        # What is the state of the judgment
        self._frame_state = 0
        # Read the number of digits in this paragraph
        self._byte_num = 0
        # Sum check bit
        self._check_sum = 0
        self._angle_data = np.zeros(8)
        self._acc_data = np.zeros(8)
        self._gyro_data = np.zeros(8)
        self._angle = np.zeros(3)
        self._acc = np.zeros(3)
        self._gyro = np.zeros(3)

    def get_states(self):
        raw_data = self._ser.read(33)
        for data in raw_data:
            if self._frame_state == 0:  # When the state is not determined, enter the following judgment
                if data == 0x55 and self._byte_num == 0:  # When 0x55 is the first digit, start reading data and increment bytenum
                    self._check_sum = data
                    self._byte_num = 1
                    continue
                elif data == 0x51 and self._byte_num == 1:  # Change the frame if byte is not 0 and 0x51 is identified
                    self._check_sum += data
                    self._frame_state = 1
                    self._byte_num = 2
                elif data == 0x52 and self._byte_num == 1:
                    self._check_sum += data
                    self._frame_state = 2
                    self._byte_num = 2
                elif data == 0x53 and self._byte_num == 1:
                    self._check_sum += data
                    self._frame_state = 3
                    self._byte_num = 2
            elif self._frame_state == 1:  # acc

                if self._byte_num < 10:  # Read 8 data
                    self._acc_data[self._byte_num - 2] = data  # Starting from 0
                    self._check_sum += data
                    self._byte_num += 1
                else:
                    if data == (self._check_sum & 0xff):  # verify check bit
                        self._acc = self.get_acc(self._acc_data)
                    self._check_sum = 0  # Each data is zeroed and a new circular judgment is made
                    self._byte_num = 0
                    self._frame_state = 0
            elif self._frame_state == 2:  # gyro

                if self._byte_num < 10:
                    self._gyro_data[self._byte_num - 2] = data
                    self._check_sum += data
                    self._byte_num += 1
                else:
                    if data == (self._check_sum & 0xff):
                        self._gyro = self.get_gyro(self._gyro_data)
                    self._check_sum = 0
                    self._byte_num = 0
                    self._frame_state = 0
            elif self._frame_state == 3:  # angle

                if self._byte_num < 10:
                    self._angle_data[self._byte_num - 2] = data
                    self._check_sum += data
                    self._byte_num += 1
                else:
                    if data == (self._check_sum & 0xff):
                        self._angle = self.get_angle(self._angle_data)
                        result = self._acc + self._gyro + self._angle
                        print(
                            "acc:%10.3f %10.3f %10.3f \ngyro:%10.3f %10.3f %10.3f \nangle:%10.3f %10.3f %10.3f"
                            % result)
                    self._check_sum = 0
                    self._byte_num = 0
                    self._frame_state = 0
        return self._angle, self._acc, self._gyro

    def get_acc(datahex):
        axl = datahex[0]
        axh = datahex[1]
        ayl = datahex[2]
        ayh = datahex[3]
        azl = datahex[4]
        azh = datahex[5]
        k_acc = 16.0
        acc_x = (axh << 8 | axl) / 32768.0 * k_acc
        acc_y = (ayh << 8 | ayl) / 32768.0 * k_acc
        acc_z = (azh << 8 | azl) / 32768.0 * k_acc
        if acc_x >= k_acc:
            acc_x -= 2 * k_acc
        if acc_y >= k_acc:
            acc_y -= 2 * k_acc
        if acc_z >= k_acc:
            acc_z -= 2 * k_acc
        return np.array([acc_x, acc_y, acc_z])

    def get_gyro(datahex):
        wxl = datahex[0]
        wxh = datahex[1]
        wyl = datahex[2]
        wyh = datahex[3]
        wzl = datahex[4]
        wzh = datahex[5]
        k_gyro = 2000.0
        gyro_x = (wxh << 8 | wxl) / 32768.0 * k_gyro
        gyro_y = (wyh << 8 | wyl) / 32768.0 * k_gyro
        gyro_z = (wzh << 8 | wzl) / 32768.0 * k_gyro
        if gyro_x >= k_gyro:
            gyro_x -= 2 * k_gyro
        if gyro_y >= k_gyro:
            gyro_y -= 2 * k_gyro
        if gyro_z >= k_gyro:
            gyro_z -= 2 * k_gyro
        return np.array([gyro_x, gyro_y, gyro_z])

    def get_angle(datahex):
        rxl = datahex[0]
        rxh = datahex[1]
        ryl = datahex[2]
        ryh = datahex[3]
        rzl = datahex[4]
        rzh = datahex[5]
        k_angle = 180.0
        angle_x = (rxh << 8 | rxl) / 32768.0 * k_angle
        angle_y = (ryh << 8 | ryl) / 32768.0 * k_angle
        angle_z = (rzh << 8 | rzl) / 32768.0 * k_angle
        if angle_x >= k_angle:
            angle_x -= 2 * k_angle
        if angle_y >= k_angle:
            angle_y -= 2 * k_angle
        if angle_z >= k_angle:
            angle_z -= 2 * k_angle
        return np.array([angle_x, angle_y, angle_z])


PORT = 'COM6'  # Windows
# PORT = '/dev/ttyUSB0' # Linux

if __name__ == '__main__':
    port = PORT  # USB serial port
    baud = 9600  # Same baud rate as the INERTIAL navigation module
    imu = IMU(port, baud)
    while (1):
        imu.get_states()

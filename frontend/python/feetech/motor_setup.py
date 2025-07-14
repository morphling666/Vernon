#!/usr/bin/env python
"""
motor_calibrate.py - Set the ID of a STServo motor via command line.
Usage: python motor_calibrate.py --id 2 --rad 20
"""
import sys
import os
import argparse

# Ensure parent directory is in sys.path for STservo_sdk import
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
from STservo_sdk import *

# Default settings
BAUDRATE = 1000000
DEVICENAME = 'COM5'  # Change as needed
FULL_ROTATION_VALUE = 4095
STS_MOVING_SPEED = 2400  # STServo moving speed
STS_MOVING_ACC = 50  # STServo moving acc


def main():
    parser = argparse.ArgumentParser(
        description='Set the ID of a STServo motor.')
    parser.add_argument('--id', type=int, required=True, help='Servo ID')
    parser.add_argument('--rad',
                        type=float,
                        default=0,
                        help='Target of the servo pos')
    parser.add_argument('--baudrate',
                        type=int,
                        default=BAUDRATE,
                        help='Baudrate (default: 1000000)')
    parser.add_argument('--device',
                        type=str,
                        default=DEVICENAME,
                        help='Device name (default: COM5)')
    args = parser.parse_args()

    portHandler = PortHandler(args.device)
    packetHandler = sts(portHandler)

    if not portHandler.openPort():
        print('Failed to open the port')
        sys.exit(1)
    if not portHandler.setBaudRate(args.baudrate):
        print('Failed to set baudrate')
        portHandler.closePort()
        sys.exit(1)

    sts_goal_position = int(args.rad * FULL_ROTATION_VALUE /
                            360)  # Goal position

    # Write STServo goal position/moving speed/moving acc
    sts_comm_result, sts_error = packetHandler.WritePosEx(
        args.id, sts_goal_position, STS_MOVING_SPEED, STS_MOVING_ACC)
    if sts_comm_result != COMM_SUCCESS:
        print("%s" % packetHandler.getTxRxResult(sts_comm_result))
    if sts_error != 0:
        print("%s" % packetHandler.getRxPacketError(sts_error))


if __name__ == '__main__':
    main()

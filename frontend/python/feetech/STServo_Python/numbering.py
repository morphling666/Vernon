#!/usr/bin/env python
"""
numbering.py - Set the ID of a STServo motor via command line.
Usage: python numbering.py --id 2
"""
import sys
import os
import argparse

# Ensure parent directory is in sys.path for STservo_sdk import
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
from STservo_sdk import *

# Default settings
OLD_ID = 1  # Default current ID of the servo
BAUDRATE = 1000000
DEVICENAME = 'COM5'  # Change as needed


def main():
    parser = argparse.ArgumentParser(
        description='Set the ID of a STServo motor.')
    parser.add_argument('--id',
                        type=int,
                        required=True,
                        help='New ID to assign to the servo')
    parser.add_argument('--old-id',
                        type=int,
                        default=OLD_ID,
                        help='Current ID of the servo (default: 1)')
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

    print(f"Setting servo ID from {args.old_id} to {args.id}...")
    # 1. Queue the ID change
    print("Unlocking EEPROM...")
    unlock_result, unlock_error = packetHandler.unLockEprom(args.old_id)
    if unlock_result == COMM_SUCCESS and unlock_error == 0:
        print("EEPROM unlocked.")
        # Now queue the ID change
        result, error = packetHandler.regWriteTxRx(args.old_id, STS_ID, 1,
                                                   [args.id])
        if result == COMM_SUCCESS and error == 0:
            print("ID change queued, sending ACTION to commit...")
            action_result = packetHandler.RegAction()
            if action_result == COMM_SUCCESS:
                print("ID change committed to EEPROM. Power cycle safe!")
                print(
                    f"Successfully changed ID from {args.old_id} to {args.id}."
                )
                # Optionally lock EEPROM again
                packetHandler.LockEprom(args.id)
            else:
                print("Failed to commit ID change with ACTION.")
        else:
            print("Failed to queue ID change.")
    else:
        print("Failed to unlock EEPROM.")

    portHandler.closePort()


if __name__ == '__main__':
    main()

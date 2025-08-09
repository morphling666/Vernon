import sys
import os
import argparse
from engine.lib_loader import libvcore
from engine.robotics.joint import BaseJointType


class RobotConfig:

    def __init__(self, joint_map: dict, link_map: dict = None):
        self.joint_map = joint_map
        self.link_map = link_map


class SimRobot:

    def __init__(self):
        # digit twin
        self._impl = libvcore.PyRobot()

    def import_from_urdf(self, path, flag=BaseJointType.FixedBase):
        self._impl.importFromURDF(path, flag.value)

    def set_cmd(self, cmd):
        pass


class PhysRobot:

    def __init__(self, config: RobotConfig) -> None:
        self.config = config

    def import_from_simulation(self, sim_robot):
        pass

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

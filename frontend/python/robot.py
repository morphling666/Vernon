import sys
import os
import argparse
from dataclasses import dataclass
from enum import Enum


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

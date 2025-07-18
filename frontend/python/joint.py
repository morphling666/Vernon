import math
from dataclasses import dataclass
from enum import Enum


class JointKind(Enum):
    Continuous = 0
    Revolute = 1
    Prismatic = 2
    Fixed = 3
    Floating = 4


class BaseJointType(Enum):
    FixedBase = 0
    FloatingBase = 1


@dataclass
class Joint:
    name: str = ""
    kind: JointKind = JointKind.Fixed
    dof: int = 0
    child_link: str = ""
    parent_link: str = ""
    id: int = -1
    actuator = None


def deg_to_radian(deg):
    return math.pi * deg / 180


def radian_to_deg(radian):
    return radian * 180 / math.pi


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

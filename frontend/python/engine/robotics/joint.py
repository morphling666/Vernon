import math
from enum import Enum
from engine.serializer import ParamField
import numpy as np


class JointKind(Enum):
    Continuous = 0
    Revolute = 1
    Prismatic = 2
    Fixed = 3
    Floating = 4


class BaseJointType(Enum):
    FixedBase = 0
    FloatingBase = 1


class Joint:
    name = ParamField(default="", ui="Text")
    kind = ParamField(default=JointKind.Fixed, require=True, ui="Text")
    child_link = ParamField(default="", require=True, ui="Text")
    parent_link = ParamField(default="", require=True, ui="Text")
    dof = ParamField(default=0, require=True, ui="Text")
    actuator = ParamField(default=None, require=False, ui="Widget")

    def __init__(self, name, kind, child_link, parent_link, dof, actuator):
        self.name = name
        self.kind = kind
        self.child_link = child_link
        self.parent_link = parent_link
        self.dof = dof
        self.actuator = actuator


def deg_to_radian(deg):
    return math.pi * deg / 180


def radian_to_deg(radian):
    return radian * 180 / math.pi


class ContinuousJoint(Joint):
    axis = ParamField(default=np.array([1, 0, 0]), ui="Text")

    def __init__(self,
                 name,
                 child,
                 parent,
                 axis=np.array([1, 0, 0]),
                 actuator=None):
        super().__init__(name=name,
                         kind=JointKind.Continuous,
                         child_link=child,
                         parent_link=parent,
                         dof=1,
                         actuator=actuator)
        self.axis = axis


class PrismaticJoint(Joint):
    direction = ParamField(default=np.array([1, 0, 0]), ui="Text")

    def __init__(self,
                 name,
                 child,
                 parent,
                 direction=np.array([1, 0, 0]),
                 actuator=None):
        super().__init__(name=name,
                         kind=JointKind.Prismatic,
                         child_link=child,
                         parent_link=parent,
                         dof=1,
                         actuator=actuator)
        self.direction = direction


class RevoluteJoint(ContinuousJoint):
    lower_limit = ParamField(default=float('-inf'), require=False, ui="Text")
    upper_limit = ParamField(default=float('inf'), require=False, ui="Text")

    def __init__(self,
                 name,
                 child,
                 parent,
                 axis=np.array([1, 0, 0]),
                 lower_limit=float('-inf'),
                 upper_limit=float('inf'),
                 actuator=None):
        super().__init__(name=name,
                         child=child,
                         parent=parent,
                         axis=axis,
                         actuator=actuator)
        self.kind = JointKind.Continuous
        self.upper_limit = upper_limit
        self.lower_limit = lower_limit

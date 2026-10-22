import numpy as np
from engine.lib_loader import libvcore
from engine.robotics.actuator import ActuatorManager
from engine.robotics.joint import BaseJointType
from engine.serializer import ParamField


class ArticulationSimBody:
    name = ParamField(default="", require=True, ui="Text")

    def __init__(self, name, scene=None):
        """Drawn in scene's world when given, else in an undrawn one."""
        self.name = name
        self._impl = libvcore.PyRobot(None if scene is None else scene._impl)

    def import_from_urdf(self, path, flag=BaseJointType.FixedBase):
        self._impl.importFromURDF(path, flag.value)

    @property
    def nq(self):
        """The length of the configuration vector."""
        return self._impl.configLength()

    @property
    def nv(self):
        """The length of the generalized velocity vector."""
        return self._impl.degreeOfFreedom()

    @property
    def dof(self):
        return self._impl.degreeOfFreedom()

    def compute_joint_torque_regressor(self, q, v, vdot):
        return self._impl.computeJointTorqueRegressor(
            np.asfortranarray(q, dtype=np.float64),
            np.asfortranarray(v, dtype=np.float64),
            np.asfortranarray(vdot, dtype=np.float64),
        )


class ArticulationPhyxBody:
    name = ParamField(default="", require=True, ui="Text")

    def __init__(
        self,
        name,
        actuator_manager: ActuatorManager = None,
        pose_manager=None,
        sensor_manager=None,
    ):
        self.name = name
        self._actuator_manager = actuator_manager
        self._pose_manager = pose_manager
        self._sensor_manager = sensor_manager
        self._joints = {}

    def import_from_urdf(self, path, flag=BaseJointType.FixedBase):
        impl = libvcore.PyRobot()
        impl.importFromURDF(path, flag.value)
        # TODO: extract sensor, actuator, pose information

    def add_actuator_manager(self, manager: ActuatorManager):
        self._actuator_manager = manager

    def add_pos_manager(self, manager):
        self._pose_manager = manager

    def add_joint(self, id, joint):
        self._joints[id] = joint

    def get_joint_states(self):
        actuator_states = self.get_actuator_states()
        return self.map_actuator_to_joint(actuator_states)

    def get_joint_forces(self):
        return self.map_actuator_to_joint_forces(
            self._actuator_manager.get_forces()
        )

    def get_actuator_states(self):
        return self._actuator_manager.get_states()

    def set_joint_cmd(self, joint_cmd):
        self._actuator_manager.set_cmd(self.map_joint_to_actuator(joint_cmd))

    def set_actuator_cmd(self, actuator_cmd):
        return self._actuator_manager.set_cmd(actuator_cmd)

    # must define in subclass
    def map_actuator_to_joint(self, actuator_states):
        pass

    def map_actuator_to_joint_forces(self, actuator_forces):
        pass

    def map_joint_to_actuator(self, joint_states):
        pass


class Robot:
    articulation = ParamField(default="", require=True, ui="Widget")

    def __init__(self, articulation):
        self.articulation = articulation
        self._impl = (
            self.articulation._impl
            if hasattr(self.articulation, "_impl")
            else None
        )

    def import_from_urdf(self, path, flag=BaseJointType.FixedBase):
        self.articulation.import_from_urdf(path, flag)

    def get_joint_states(self):
        return self.articulation.get_joint_states()

    def get_joint_forces(self):
        return self.articulation.get_joint_forces()

    def set_joint_cmd(self, joint_cmd):
        self.articulation.set_joint_cmd(joint_cmd)

    def set_actuator_cmd(self, actuator_cmd):
        self.articulation.set_actuator_cmd(actuator_cmd)

    @property
    def name(self):
        return self.articulation.name

    @name.setter
    def name(self, value):
        self.articulation.name = value

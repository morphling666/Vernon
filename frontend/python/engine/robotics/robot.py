from shlex import join
import sys
import os
import argparse
from engine.lib_loader import libvcore
from engine.robotics.joint import BaseJointType
from engine.serializer import ParamField
from frontend.python.engine.robotics.actuator import ActuatorManager


class ArticulationSimBody:

    def __init__(self, name):
        self.name = name
        self._impl = libvcore.PyRobot()

    def import_from_urdf(self, path, flag=BaseJointType.FixedBase):
        self._impl.importFromURDF(path, flag.value)

    @property
    def nq(self):
        # configuration num
        self._impl.configuration_num()

    @property
    def nv(self):
        # configuration num
        self._impl.degreeOfFreedom()

    @property
    def dof(self):
        self._impl.degreeOfFreedom()


class ArticulationPhyxBody:
    name = ParamField(default="", require=True, ui="Text")

    def __init__(self,
                 name,
                 actuator_manager: ActuatorManager = None,
                 pose_manager=None,
                 sensor_manager=None):
        self.name = name
        self._actuator_manager = actuator_manager
        self._pose_manager = pose_manager
        self._sensor_manager = sensor_manager
        self._joints = {}
        self._joint2motor_idx = {}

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
        pass


class Robot:
    articulation = ParamField(default="", require=True, ui="Widget")

    def __init__(self, articulation):
        self.articulation = articulation

    def import_from_urdf(self, path, flag=BaseJointType.FixedBase):
        self.articulation.import_from_urdf(path, flag)

    def get_joint_states(self):
        return self.articulation.get_joint_states()
        joint_states = {}
        motor_states = self.motor_manager.get_motor_states()
        for id in motor_states.keys():
            motor_pos, motor_vel = motor_states[id]
            init_pos, init_motor_pos = self.init_states[id]
            joint_pos = init_pos + FeetechSTServo.pos_to_radian(
                (motor_pos - init_motor_pos) * self._motor_multiplier[id])
            joint_vel = FeetechSTServo.speed_to_rad_per_sec(
                motor_vel * self._motor_multiplier[id])
            joint_states[id] = (joint_pos + init_pos, joint_vel)

        return joint_states

    def record_states(self):
        # serialize
        motor_states = self.actuator_manager.get_states()
        filename = os.path.join(project_path, self.config_file)
        print(f"record motor_states: {motor_states}")
        serializable_state = {
            str(id): [motor_pos, motor_vel]
            for id, (motor_pos, motor_vel) in motor_states.items()
        }
        with open(filename, "w") as f:
            json.dump(serializable_state, f, indent=2)
        print(f"Motor state saved to {filename}")

    def reset(self):
        if self.calibrate:
            print(f"Prepare calibrating:")
            return
        filename = os.path.join(project_path, self.config_file)
        motor_cmd = {}
        if os.path.exists(filename):
            with open(filename, "r") as f:
                loaded = json.load(f)
            # Convert lists back to tuples and keys to int
            for id_str, state in loaded.items():
                motor_id = int(id_str)
                motor_pos, motor_vel = state
                print(
                    f"motor {motor_id}, motor_pos={motor_pos}, motor_vel={motor_vel}"
                )
                motor_cmd[motor_id] = (motor_pos, STS_MOVING_SPEED)
                self.init_states_mapping[motor_id] = (0, motor_pos)
            self.motor_manager.set_cmd(motor_cmd)

    def set_joint_cmd(self, joint_cmd):
        motor_cmd = {}
        for id, target_pos in cmd.items():
            init_pos, init_motor_pos = self.init_states_mapping[id]
            joint = self.joints_map[id]
            target_pos = max(joint.lower_limit,
                             min(target_pos, joint.upper_limit))
            print(f"motor {id}, target_pos={target_pos}")
            target_motor_pos = init_motor_pos + FeetechSTServo.radian_to_pos(
                (target_pos - init_pos) * self._motor_multiplier[id])
            motor_cmd[id] = (target_motor_pos, STS_MOVING_SPEED)

        self.motor_manager.set_cmd(motor_cmd)
        self.actuator_manager.set_joint_cmd(joint_cmd)


class SimRobot:
    name = ParamField(default="", require=True, ui="Text")

    def __init__(self, name):
        # digit twin
        self.name = name
        self._joint_map = {}
        self._link_map = {}

    def import_from_urdf(self, path, flag=BaseJointType.FixedBase):
        impl = libvcore.PyRobot()
        impl.importFromURDF(path, flag.value)
        name = impl.name

    def set_cmd(self, cmd):
        pass


class PhysRobot:
    name = ParamField(default="", require=True, ui="Text")
    actuator_manager = ParamField(default=None, require=True, ui="Widget")
    joints_map = ParamField(default={}, require=True, ui="Dict")

    def __init__(self, name, actuator_manager, joints_map):
        self.name = name
        self.actuator_manager = actuator_manager
        self.joints_map = joints_map
        self._init_joint_states = None

    def import_from_simulation(self, sim_robot):
        pass

    def get_joint_states(self):
        return self.actuator_manager.get_joint_states(self._init_joint_states)
        joint_states = {}
        motor_states = self.motor_manager.get_motor_states()
        for id in motor_states.keys():
            motor_pos, motor_vel = motor_states[id]
            init_pos, init_motor_pos = self.init_states[id]
            joint_pos = init_pos + FeetechSTServo.pos_to_radian(
                (motor_pos - init_motor_pos) * self._motor_multiplier[id])
            joint_vel = FeetechSTServo.speed_to_rad_per_sec(
                motor_vel * self._motor_multiplier[id])
            joint_states[id] = (joint_pos + init_pos, joint_vel)

        return joint_states

    def record_states(self):
        # serialize
        motor_states = self.actuator_manager.get_states()
        filename = os.path.join(project_path, self.config_file)
        print(f"record motor_states: {motor_states}")
        serializable_state = {
            str(id): [motor_pos, motor_vel]
            for id, (motor_pos, motor_vel) in motor_states.items()
        }
        with open(filename, "w") as f:
            json.dump(serializable_state, f, indent=2)
        print(f"Motor state saved to {filename}")

    def reset(self):
        if self.calibrate:
            print(f"Prepare calibrating:")
            return
        filename = os.path.join(project_path, self.config_file)
        motor_cmd = {}
        if os.path.exists(filename):
            with open(filename, "r") as f:
                loaded = json.load(f)
            # Convert lists back to tuples and keys to int
            for id_str, state in loaded.items():
                motor_id = int(id_str)
                motor_pos, motor_vel = state
                print(
                    f"motor {motor_id}, motor_pos={motor_pos}, motor_vel={motor_vel}"
                )
                motor_cmd[motor_id] = (motor_pos, STS_MOVING_SPEED)
                self.init_states_mapping[motor_id] = (0, motor_pos)
            self.motor_manager.set_cmd(motor_cmd)

    def set_joint_cmd(self, joint_cmd):
        motor_cmd = {}
        for id, target_pos in cmd.items():
            init_pos, init_motor_pos = self.init_states_mapping[id]
            joint = self.joints_map[id]
            target_pos = max(joint.lower_limit,
                             min(target_pos, joint.upper_limit))
            print(f"motor {id}, target_pos={target_pos}")
            target_motor_pos = init_motor_pos + FeetechSTServo.radian_to_pos(
                (target_pos - init_pos) * self._motor_multiplier[id])
            motor_cmd[id] = (target_motor_pos, STS_MOVING_SPEED)

        self.motor_manager.set_cmd(motor_cmd)
        self.actuator_manager.set_joint_cmd(joint_cmd)

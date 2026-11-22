"""Cooks robot prefabs into world templates: a robot manifest (`*.robot.json`), its URDF and its motors
(`*.motor.json`), read as robotics/robot_assets.cpp and physics/physics_assets.cpp read them.

A URDF link is a template link whose frame is its joint's: the child link's frame, as URDF places it. A root link no
joint names hangs from the world on the manifest's base, free (the default) or fixed. Mesh collisions are not cooked
yet; the robot's primitive collisions are.
"""

from __future__ import annotations

import json
import math
import re
import xml.etree.ElementTree as ElementTree
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .reference import matrix_quaternion, quaternion_matrix
from .template import (
    Actuator,
    JointDynamics,
    JointType,
    Material,
    Motor,
    MotorControl,
    ShapeKind,
    TemplateBuilder,
)

WORLD_LINK = "world"
LITTLEDOG = (
    Path(__file__).resolve().parents[4]
    / "assets"
    / "builtin"
    / "robotics"
    / "urdf"
    / "littledog"
    / "littledog.robot.json"
)


@dataclass
class RobotIndex:
    """Where a cooked robot's links landed in the template."""

    name: str
    links: dict[str, int] = field(default_factory=dict)
    # One-dof joints by name, with their template link.
    joints: dict[str, int] = field(default_factory=dict)
    actuated: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)


def rpy_matrix(rpy) -> np.ndarray:
    """URDF's fixed-axis roll, pitch, yaw: `Rz(yaw) Ry(pitch) Rx(roll)`."""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _strip(element: ElementTree.Element) -> None:
    for node in element.iter():
        if "}" in node.tag:
            node.tag = node.tag.split("}", 1)[1]


def _numbers(text: str | None, count: int, default) -> np.ndarray:
    if text is None:
        return np.asarray(default, dtype=np.float64)
    values = np.array([float(value) for value in text.split()])
    if values.size != count or not np.all(np.isfinite(values)):
        raise ValueError(f"expected {count} finite numbers, got {text!r}")
    return values


def _origin(
    element: ElementTree.Element | None,
) -> tuple[np.ndarray, np.ndarray]:
    origin = element.find("origin") if element is not None else None
    if origin is None:
        return np.zeros(3), np.eye(3)
    return _numbers(origin.get("xyz"), 3, np.zeros(3)), rpy_matrix(
        _numbers(origin.get("rpy"), 3, np.zeros(3))
    )


def load_motor(path: Path) -> tuple[str, Motor]:
    document = json.loads(path.read_text(encoding="utf-8"))
    if document.get("type") != "motor":
        raise ValueError(f"{path} is not a motor")
    control = {
        "torque": MotorControl.TORQUE,
        "position": MotorControl.POSITION,
        "velocity": MotorControl.VELOCITY,
    }[document.get("control", "torque")]
    dc = document.get("dc")
    motor = Motor(
        control=control,
        kp=float(document.get("kp", 0.0)),
        kv=float(document.get("kv", 0.0)),
        effort_limit=float(document.get("effort_limit", math.inf)),
        saturation=float(dc["saturation_effort"]) if dc else None,
        velocity_limit=float(dc["velocity_limit"]) if dc else None,
        rotor_inertia=float(document.get("rotor_inertia", 0.0)),
    )
    return document["id"], motor


def _motors_beside(directory: Path) -> dict[str, Motor]:
    motors = {}
    for path in sorted(directory.glob("*.motor.json")):
        identifier, motor = load_motor(path)
        motors[identifier] = motor
    return motors


def add_robot(
    builder: TemplateBuilder,
    manifest: str | Path,
    *,
    position=(0.0, 0.0, 0.0),
    rotation=(1.0, 0.0, 0.0, 0.0),
    material: Material | None = None,
    name: str | None = None,
) -> RobotIndex:
    """Adds the robot of `manifest` to `builder`, its base at `position` and `rotation` (w, x, y, z)."""
    manifest = Path(manifest)
    document = json.loads(manifest.read_text(encoding="utf-8"))
    if document.get("type") != "robot":
        raise ValueError(f"{manifest} is not a robot manifest")
    base = document.get("base", "free")
    if base not in ("free", "fixed"):
        raise ValueError(f"{manifest}: base must be 'free' or 'fixed'")
    motors = _motors_beside(manifest.parent)
    groups = []
    for group in document.get("actuators", []):
        motor_id = group["motor"]
        if motor_id not in motors:
            raise ValueError(
                f"{manifest}: motor {motor_id} is not beside the manifest"
            )
        control_range = (
            tuple(group["control_range"]) if "control_range" in group else None
        )
        groups.append(
            (
                re.compile(group["joints"]),
                motors[motor_id],
                float(group.get("gear", 1.0)),
                control_range,
            )
        )

    urdf = ElementTree.parse(manifest.parent / document["source"]).getroot()
    _strip(urdf)
    robot = RobotIndex(name or urdf.get("name", manifest.stem))
    links = {link.get("name"): link for link in urdf.findall("link")}
    joints = urdf.findall("joint")
    child_joint = {joint.find("child").get("link"): joint for joint in joints}
    children: dict[str, list[ElementTree.Element]] = {}
    for joint in joints:
        children.setdefault(joint.find("parent").get("link"), []).append(joint)
    transmitted = {
        joint.get("name")
        for transmission in urdf.findall("transmission")
        for joint in transmission.findall("joint")
    }

    placement = np.asarray(position, dtype=np.float64)
    placement_rotation = np.asarray(rotation, dtype=np.float64)
    placement_rotation = placement_rotation / np.linalg.norm(placement_rotation)
    material = material or Material()

    def actuator_for(joint_name: str) -> Actuator | None:
        for pattern, motor, gear, control_range in groups:
            if pattern.fullmatch(joint_name):
                return Actuator(
                    motor=motor, gear=gear, control_range=control_range
                )
        if joint_name in transmitted:
            return Actuator(motor=Motor(control=MotorControl.TORQUE))
        return None

    def add(
        link_name: str, parent: int, joint: ElementTree.Element | None
    ) -> None:
        element = links[link_name]
        inertial = element.find("inertial")
        mass = 0.0
        inertia = np.zeros((3, 3))
        center = np.zeros(3)
        if inertial is not None:
            mass_element = inertial.find("mass")
            mass = (
                float(mass_element.get("value"))
                if mass_element is not None
                else 0.0
            )
            center, frame = _origin(inertial)
            entries = inertial.find("inertia")
            if entries is not None:
                get = lambda key: float(entries.get(key, "0"))  # noqa: E731
                local = np.array(
                    [
                        [get("ixx"), get("ixy"), get("ixz")],
                        [get("ixy"), get("iyy"), get("iyz")],
                        [get("ixz"), get("iyz"), get("izz")],
                    ]
                )
                inertia = frame @ local @ frame.T
        kind = JointType.FIXED
        axis = np.array([1.0, 0.0, 0.0])
        rest_position = np.zeros(3)
        rest_rotation = np.array([1.0, 0.0, 0.0, 0.0])
        limit = None
        dynamics = JointDynamics()
        actuator = None
        initial = None
        joint_name = link_name
        if joint is None:
            # A root on the manifest's base.
            if base == "free":
                kind = JointType.FREE
                initial = np.concatenate([placement_rotation, placement])
            else:
                rest_position = placement
                rest_rotation = placement_rotation
        else:
            joint_name = joint.get("name")
            urdf_type = joint.get("type")
            offset, frame = _origin(joint)
            rest_position = offset
            rest_rotation = matrix_quaternion(frame)
            if parent < 0:
                frame_world = quaternion_matrix(placement_rotation)
                rest_position = placement + frame_world @ offset
                rest_rotation = matrix_quaternion(frame_world @ frame)
            axis_element = joint.find("axis")
            axis = _numbers(
                axis_element.get("xyz") if axis_element is not None else None,
                3,
                (1.0, 0.0, 0.0),
            )
            axis = axis / np.linalg.norm(axis)
            limit_element = joint.find("limit")
            if urdf_type in ("revolute", "prismatic"):
                kind = (
                    JointType.REVOLUTE
                    if urdf_type == "revolute"
                    else JointType.PRISMATIC
                )
                if (
                    limit_element is not None
                    and limit_element.get("lower")
                    and limit_element.get("upper")
                ):
                    limit = (
                        float(limit_element.get("lower")),
                        float(limit_element.get("upper")),
                    )
            elif urdf_type == "continuous":
                kind = JointType.REVOLUTE
            elif urdf_type == "floating":
                kind = JointType.FREE
                initial = np.concatenate([matrix_quaternion(frame), offset])
                rest_position = np.zeros(3)
                rest_rotation = np.array([1.0, 0.0, 0.0, 0.0])
            elif urdf_type != "fixed":
                raise ValueError(
                    f"{manifest}: joint {joint_name} is {urdf_type}, which templates do not take"
                )
            dynamics_element = joint.find("dynamics")
            if dynamics_element is not None:
                dynamics = JointDynamics(
                    damping=float(dynamics_element.get("damping", 0.0)),
                    frictionloss=float(dynamics_element.get("friction", 0.0)),
                )
            if kind in (JointType.REVOLUTE, JointType.PRISMATIC):
                actuator = actuator_for(joint_name)
        index = builder.add_link(
            link_name,
            parent,
            kind,
            mass=mass,
            inertia=inertia,
            center=center,
            axis=axis,
            position=rest_position,
            rotation=rest_rotation,
            dynamics=dynamics,
            limit=limit,
            actuator=actuator,
            joint_name=joint_name,
            initial=initial,
        )
        robot.links[link_name] = index
        if kind in (JointType.REVOLUTE, JointType.PRISMATIC):
            robot.joints[joint_name] = index
            if actuator is not None:
                robot.actuated.append(joint_name)
        for number, collision in enumerate(element.findall("collision")):
            offset, frame = _origin(collision)
            geometry = collision.find("geometry")
            shape = (
                geometry[0] if geometry is not None and len(geometry) else None
            )
            label = collision.get("name") or f"{link_name}_{number}"
            if shape is None:
                continue
            if shape.tag == "box":
                kind_, size = (
                    ShapeKind.BOX,
                    _numbers(shape.get("size"), 3, None) / 2.0,
                )
            elif shape.tag == "sphere":
                kind_, size = ShapeKind.SPHERE, (float(shape.get("radius")),)
            elif shape.tag in ("capsule", "cylinder"):
                kind_ = (
                    ShapeKind.CAPSULE
                    if shape.tag == "capsule"
                    else ShapeKind.CYLINDER
                )
                size = (
                    float(shape.get("radius")),
                    float(shape.get("length")) / 2.0,
                )
            else:
                robot.warnings.append(
                    f"collision {label} of link {link_name} is a {shape.tag}, which is not cooked"
                )
                continue
            builder.add_shape(
                index,
                kind_,
                size,
                position=offset,
                rotation=matrix_quaternion(frame),
                material=material,
                name=label,
            )
        for child in children.get(link_name, []):
            add(child.find("child").get("link"), index, child)

    roots = [
        name for name in links if name not in child_joint and name != WORLD_LINK
    ]
    for joint in children.get(WORLD_LINK, []):
        add(joint.find("child").get("link"), -1, joint)
    for root in roots:
        add(root, -1, None)
    return robot

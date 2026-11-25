"""A world template: the robots and props of one world as plain arrays, which `Model` instantiates per world.

Links are in depth-first order: each link's subtree follows it, contiguous, so a link is on another's path to its root
exactly when the other is in its subtree's span (`topology`'s spans). A link's frame is its joint's frame, moved by the
joint's coordinates: `world_from_link = world_from_parent * rest * motion(q)`. A root (parent -1) hangs from the world
frame; a free body is a root on a free joint.

Joint coordinates, `q` along the configuration and `v` along the velocity:

- revolute: the angle about `axis`, its rate;
- prismatic: the offset along `axis`, its rate;
- ball: the rotation from the rest frame as a unit quaternion (w, x, y, z); the angular velocity relative to the
  parent, along the rest frame's axes;
- free: that quaternion, then the position; the angular velocity, then the origin's velocity. A free joint hangs from
  the world at an identity rest frame, so all are along world axes, which stay put as the body turns.
"""

from __future__ import annotations

import enum
from dataclasses import dataclass, field

import numpy as np

GRAVITY = 9.80665


class JointType(enum.IntEnum):
    FIXED = 0
    REVOLUTE = 1
    PRISMATIC = 2
    BALL = 3
    FREE = 4


JOINT_DOF = {
    JointType.FIXED: 0,
    JointType.REVOLUTE: 1,
    JointType.PRISMATIC: 1,
    JointType.BALL: 3,
    JointType.FREE: 6,
}
JOINT_CONFIG = {
    JointType.FIXED: 0,
    JointType.REVOLUTE: 1,
    JointType.PRISMATIC: 1,
    JointType.BALL: 4,
    JointType.FREE: 7,
}
# A particle's `link` articulation: a free body that keeps its rotation, its origin at its center of mass, so its
# angular dofs decouple from its linear ones and stay at rest.
PARTICLE = -2


class ShapeKind(enum.IntEnum):
    SPHERE = 0
    CAPSULE = 1
    BOX = 2
    CYLINDER = 3
    # Static only: the solid below the plane through the shape's position, normal to its local z.
    PLANE = 4
    # Static only: a triangle mesh or heightmap, its triangles cooked into the scene's surface table.
    MESH = 5
    # One triangle of a mesh, which pairs in place of the mesh; never a shape's kind.
    TRIANGLE = 6
    # A convex hull from the scene's hull table (`hulls.py`); its size is the half box about its origin holding it.
    HULL = 7
    # A closed mesh's signed distance field from the scene's field table (`sdf.py`); its size is the half box about
    # its origin holding the mesh.
    SDF = 8


class LoopKind(enum.IntEnum):
    """The cut joint closing a loop, between frames on two links: what of their relative motion it leaves free."""

    WELD = 0
    REVOLUTE = 1  # about the frames' z axes
    BALL = 2


class MotorControl(enum.IntEnum):
    NONE = 0
    TORQUE = 1
    POSITION = 2
    VELOCITY = 3


class Combine(enum.IntEnum):
    """How two materials combine a coefficient; the later mode of the two wins."""

    AVERAGE = 0
    MIN = 1
    MAX = 2
    MULTIPLY = 3


@dataclass(frozen=True)
class Material:
    friction: float = 0.5
    torsional_friction: float = 0.0
    rolling_friction: float = 0.0
    restitution: float = 0.0
    # Kelvin-Voigt stiffness and damping; a stiffness of 0 is rigid.
    stiffness: float = 0.0
    damping: float = 0.0
    friction_combine: Combine = Combine.AVERAGE
    restitution_combine: Combine = Combine.AVERAGE
    # A hydroelastic shape's pressure rises by `hydroelastic_modulus` over `hydroelastic_thickness` of depth (Pa, m);
    # a pair of such shapes with a field touches over a pressure patch, a modulus of 0 by points.
    # `hydroelastic_dissipation` is the patch's Kelvin-Voigt time (s).
    hydroelastic_modulus: float = 0.0
    hydroelastic_thickness: float = 0.01
    hydroelastic_dissipation: float = 0.0
    # Of two materials of different priorities, the higher's frictions and restitution are the contact's, uncombined,
    # as MuJoCo's geom `priority`.
    priority: int = 0

    @property
    def dissipation(self) -> float:
        return self.damping / self.stiffness if self.stiffness > 0.0 else 0.0

    @property
    def pressure_slope(self) -> float:
        """How fast the hydroelastic pressure rises with depth (Pa/m), 0 when the material touches by points."""
        return (
            self.hydroelastic_modulus / self.hydroelastic_thickness
            if self.hydroelastic_modulus > 0.0
            else 0.0
        )


@dataclass(frozen=True)
class Motor:
    control: MotorControl = MotorControl.TORQUE
    kp: float = 0.0
    kv: float = 0.0
    effort_limit: float = float("inf")
    # A DC motor's torque-speed curve: `saturation * (+-1 - speed / velocity_limit)` within the effort limit.
    saturation: float | None = None
    velocity_limit: float | None = None
    rotor_inertia: float = 0.0


@dataclass(frozen=True)
class Actuator:
    motor: Motor
    gear: float = 1.0
    control_range: tuple[float, float] | None = None


@dataclass
class JointDynamics:
    armature: float = 0.0
    damping: float = 0.0
    frictionloss: float = 0.0
    stiffness: float = 0.0
    springref: float = 0.0


@dataclass
class Link:
    name: str
    parent: int
    joint: JointType
    axis: np.ndarray
    rest_position: np.ndarray
    rest_rotation: np.ndarray  # quaternion (w, x, y, z)
    mass: float
    center: np.ndarray  # center of mass in the link frame
    inertia: np.ndarray  # 3x3 about the center of mass, along the link axes
    dynamics: JointDynamics = field(default_factory=JointDynamics)
    limit: tuple[float, float] | None = None
    actuator: Actuator | None = None
    joint_name: str = ""
    # The joint's configuration the template starts at; None for its rest frame.
    initial: np.ndarray | None = None


@dataclass
class Shape:
    link: int
    kind: ShapeKind
    size: np.ndarray  # sphere (r); capsule, cylinder (r, half length along z); box (half extents)
    position: np.ndarray
    rotation: np.ndarray
    material: int
    name: str = ""
    # Its collision groups and the groups it meets (broadphase.py `admits`).
    group: int = 1
    mask: int = -1


@dataclass
class Loop:
    kind: LoopKind
    link_a: int
    position_a: np.ndarray
    rotation_a: np.ndarray
    link_b: int  # -1 for the world frame
    position_b: np.ndarray
    rotation_b: np.ndarray
    name: str = ""


def _vector(value, size: int = 3) -> np.ndarray:
    array = np.asarray(value, dtype=np.float64).reshape(size)
    if not np.all(np.isfinite(array)):
        raise ValueError(f"expected finite values, got {value!r}")
    return array


def _unit_quaternion(value) -> np.ndarray:
    quaternion = _vector(value, 4)
    norm = np.linalg.norm(quaternion)
    if not norm > 0.0:
        raise ValueError("a rotation quaternion must not be zero")
    return quaternion / norm


IDENTITY_ROTATION = np.array([1.0, 0.0, 0.0, 0.0])


class TemplateBuilder:
    """Builds a world template link by link; the ground's material is material 0."""

    def __init__(self, ground_material: Material | None = None) -> None:
        self.links: list[Link] = []
        self.shapes: list[Shape] = []
        self.loops: list[Loop] = []
        self.materials: list[Material] = [ground_material or Material()]
        self._material_index: dict[Material, int] = {self.materials[0]: 0}

    def material(self, material: Material) -> int:
        if material not in self._material_index:
            self._material_index[material] = len(self.materials)
            self.materials.append(material)
        return self._material_index[material]

    def add_link(
        self,
        name: str,
        parent: int,
        joint: JointType,
        *,
        mass: float,
        inertia=None,
        center=(0.0, 0.0, 0.0),
        axis=(0.0, 0.0, 1.0),
        position=(0.0, 0.0, 0.0),
        rotation=IDENTITY_ROTATION,
        dynamics: JointDynamics | None = None,
        limit: tuple[float, float] | None = None,
        actuator: Actuator | None = None,
        joint_name: str = "",
        initial=None,
    ) -> int:
        if parent >= len(self.links) or parent < -1:
            raise ValueError(
                f"link {name!r} names parent {parent}, which is not an earlier link"
            )
        if joint is JointType.FREE and parent != -1:
            raise ValueError(
                f"link {name!r}: a free joint hangs from the world"
            )
        axis = _vector(axis)
        if joint in (JointType.REVOLUTE, JointType.PRISMATIC):
            norm = np.linalg.norm(axis)
            if not norm > 0.0:
                raise ValueError(f"link {name!r} moves along a zero axis")
            axis = axis / norm
        inertia_matrix = (
            np.zeros((3, 3))
            if inertia is None
            else np.asarray(inertia, dtype=np.float64)
        )
        if inertia_matrix.shape == (3,):
            inertia_matrix = np.diag(inertia_matrix)
        if limit is not None and not limit[0] <= limit[1]:
            raise ValueError(
                f"link {name!r} has a limit whose lower side is above its upper"
            )
        if limit is not None and joint not in (
            JointType.REVOLUTE,
            JointType.PRISMATIC,
        ):
            raise ValueError(
                f"link {name!r}: only revolute and prismatic joints have limits"
            )
        if actuator is not None and joint not in (
            JointType.REVOLUTE,
            JointType.PRISMATIC,
        ):
            raise ValueError(
                f"link {name!r}: only revolute and prismatic joints have actuators"
            )
        self.links.append(
            Link(
                name=name,
                parent=parent,
                joint=JointType(joint),
                axis=axis,
                rest_position=_vector(position),
                rest_rotation=_unit_quaternion(rotation),
                mass=float(mass),
                center=_vector(center),
                inertia=inertia_matrix,
                dynamics=dynamics or JointDynamics(),
                limit=limit,
                actuator=actuator,
                joint_name=joint_name or name,
                initial=None
                if initial is None
                else _vector(initial, JOINT_CONFIG[JointType(joint)]),
            )
        )
        return len(self.links) - 1

    def add_shape(
        self,
        link: int,
        kind: ShapeKind,
        size,
        *,
        position=(0.0, 0.0, 0.0),
        rotation=IDENTITY_ROTATION,
        material: Material | None = None,
        name: str = "",
        group: int = 1,
        mask: int = -1,
    ) -> int:
        if not 0 <= link < len(self.links):
            raise ValueError(
                f"shape {name!r} names link {link}, which does not exist"
            )
        size = np.asarray(size, dtype=np.float64).reshape(-1)
        expected = {
            ShapeKind.SPHERE: 1,
            ShapeKind.CAPSULE: 2,
            ShapeKind.CYLINDER: 2,
            ShapeKind.BOX: 3,
        }[kind]
        if size.size != expected or not np.all(size > 0.0):
            raise ValueError(
                f"shape {name!r} of kind {kind.name} needs {expected} positive sizes"
            )
        padded = np.zeros(3)
        padded[: size.size] = size
        self.shapes.append(
            Shape(
                link=link,
                kind=ShapeKind(kind),
                size=padded,
                position=_vector(position),
                rotation=_unit_quaternion(rotation),
                material=self.material(material or Material()),
                name=name,
                group=int(group),
                mask=int(mask),
            )
        )
        return len(self.shapes) - 1

    def add_loop(
        self,
        kind: LoopKind,
        link_a: int,
        link_b: int,
        *,
        position_a=(0.0, 0.0, 0.0),
        rotation_a=IDENTITY_ROTATION,
        position_b=(0.0, 0.0, 0.0),
        rotation_b=IDENTITY_ROTATION,
        name: str = "",
    ) -> int:
        if (
            not 0 <= link_a < len(self.links)
            or not -1 <= link_b < len(self.links)
            or link_a == link_b
        ):
            raise ValueError(
                f"loop {name!r} joins links {link_a} and {link_b}, which are not two links"
            )
        self.loops.append(
            Loop(
                kind=LoopKind(kind),
                link_a=link_a,
                position_a=_vector(position_a),
                rotation_a=_unit_quaternion(rotation_a),
                link_b=link_b,
                position_b=_vector(position_b),
                rotation_b=_unit_quaternion(rotation_b),
                name=name,
            )
        )
        return len(self.loops) - 1

    def build(self, gravity=(0.0, 0.0, -GRAVITY)) -> WorldTemplate:
        template = WorldTemplate(
            links=list(self.links),
            shapes=list(self.shapes),
            loops=list(self.loops),
            materials=list(self.materials),
            gravity=_vector(gravity),
        )
        template.validate()
        return template


# Per-dof joint parameters.
DOF_ARMATURE = 0
DOF_DAMPING = 1
DOF_FRICTIONLOSS = 2
DOF_STIFFNESS = 3
DOF_SPRINGREF = 4
DOF_LOWER = 5
DOF_UPPER = 6
DOF_LIMITED = 7
DOF_FIELDS = 8
# Per-dof actuator parameters; control 0 is no actuator.
ACT_CONTROL = 0
ACT_GEAR = 1
ACT_KP = 2
ACT_KV = 3
ACT_EFFORT = 4
ACT_SATURATION = 5
ACT_VELOCITY_LIMIT = 6
ACT_LOW = 7
ACT_HIGH = 8
ACT_FLAGS = 9
ACT_FIELDS = 10
# ACT_FLAGS bits.
ACT_HAS_RANGE = 1
ACT_HAS_DC = 2
# Material parameters, the combine modes as numbers.
MAT_FRICTION = 0
MAT_TORSIONAL = 1
MAT_ROLLING = 2
MAT_RESTITUTION = 3
MAT_STIFFNESS = 4
MAT_DISSIPATION = 5
MAT_FRICTION_COMBINE = 6
MAT_RESTITUTION_COMBINE = 7
MAT_PRESSURE_SLOPE = 8
MAT_HYDRO_DISSIPATION = 9
MAT_PRIORITY = 10
MAT_FIELDS = 11
# Link inertia: mass, center (3), then the rotational inertia about the center (xx, yy, zz, xy, xz, yz).
INERTIA_FIELDS = 10


def material_rows(materials) -> np.ndarray:
    """A row of MAT_FIELDS per material."""
    result = np.zeros((len(materials), MAT_FIELDS))
    for index, material in enumerate(materials):
        result[index] = [
            material.friction,
            material.torsional_friction,
            material.rolling_friction,
            material.restitution,
            material.stiffness,
            material.dissipation,
            int(material.friction_combine),
            int(material.restitution_combine),
            material.pressure_slope,
            material.hydroelastic_dissipation,
            material.priority,
        ]
    return result


@dataclass(frozen=True)
class SensorOptions:
    # Per IMU its link name, and its position and rotation (w, x, y, z) in the link's frame.
    imus: tuple[tuple[str, tuple[float, ...], tuple[float, ...]], ...] = ()
    # The link a height scan follows, and the scan's ray origins in that link's heading frame.
    ray_link: str | None = None
    rays: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))

    def ray_origins(self) -> np.ndarray:
        return np.asarray(self.rays, dtype=np.float64).reshape(-1, 3)

    def layout_row(
        self, template: WorldTemplate, imus: int, rays: int
    ) -> dict[str, np.ndarray]:
        """One row of `kernels.SensorLayout` for `template`, padded to `imus` IMUs and `rays` rays."""
        origins = self.ray_origins()
        if len(self.imus) > imus or origins.shape[0] > rays:
            raise ValueError(f"a row takes at most {imus} IMUs and {rays} rays")
        imu_links = np.zeros(imus, dtype=np.int32)
        imu_frames = np.zeros((imus, 7))
        imu_frames[:, 3] = 1.0
        for index, (name, position, rotation) in enumerate(self.imus):
            imu_links[index] = template.link_index(name)
            imu_frames[index, 0:3] = position
            imu_frames[index, 3:7] = np.asarray(rotation) / np.linalg.norm(
                rotation
            )
        padded = np.zeros((rays, 3))
        padded[: origins.shape[0]] = origins
        return {
            "counts": np.array(
                [len(self.imus), origins.shape[0]], dtype=np.int32
            ),
            "imu_links": imu_links,
            "imu_frames": imu_frames,
            "ray_links": np.array(
                template.link_index(self.ray_link)
                if self.ray_link is not None
                else 0,
                dtype=np.int32,
            ),
            "rays": padded,
        }


NO_SENSORS = SensorOptions()


@dataclass
class WorldTemplate:
    links: list[Link]
    shapes: list[Shape]
    loops: list[Loop]
    materials: list[Material]
    gravity: np.ndarray

    # ---- sizes and offsets -------------------------------------------------------------------------------------------

    @property
    def link_count(self) -> int:
        return len(self.links)

    @property
    def dof_starts(self) -> np.ndarray:
        return np.cumsum([0] + [JOINT_DOF[link.joint] for link in self.links])[
            :-1
        ].astype(np.int32)

    @property
    def config_starts(self) -> np.ndarray:
        return np.cumsum(
            [0] + [JOINT_CONFIG[link.joint] for link in self.links]
        )[:-1].astype(np.int32)

    @property
    def dof_count(self) -> int:
        return int(sum(JOINT_DOF[link.joint] for link in self.links))

    @property
    def config_count(self) -> int:
        return int(sum(JOINT_CONFIG[link.joint] for link in self.links))

    def link_index(self, name: str) -> int:
        for index, link in enumerate(self.links):
            if link.name == name:
                return index
        raise KeyError(f"the template has no link {name!r}")

    def joint_dof(self, joint_name: str) -> int:
        for index, link in enumerate(self.links):
            if link.joint_name == joint_name and JOINT_DOF[link.joint] == 1:
                return int(self.dof_starts[index])
        raise KeyError(f"the template has no one-dof joint {joint_name!r}")

    # ---- arrays ------------------------------------------------------------------------------------------------------

    def topology(self) -> dict[str, np.ndarray]:
        """Shared across worlds: per link its parent, joint type, first dof and configuration entry, and its tree's
        root; its axis; its rest pose (position, then rotation quaternion); and its subtree's link count, itself
        included."""
        roots = np.zeros(self.link_count, dtype=np.int32)
        spans = np.ones(self.link_count, dtype=np.int32)
        for index, link in enumerate(self.links):
            roots[index] = index if link.parent < 0 else roots[link.parent]
        for index in range(self.link_count - 1, -1, -1):
            parent = self.links[index].parent
            if parent >= 0:
                spans[parent] += spans[index]
        joints = np.zeros((self.link_count, 5), dtype=np.int32)
        joints[:, 0] = [link.parent for link in self.links]
        joints[:, 1] = [int(link.joint) for link in self.links]
        joints[:, 2] = self.dof_starts
        joints[:, 3] = self.config_starts
        joints[:, 4] = roots
        frames = np.zeros((self.link_count, 10))
        for index, link in enumerate(self.links):
            frames[index, 0:3] = link.axis
            frames[index, 3:6] = link.rest_position
            frames[index, 6:10] = link.rest_rotation
        return {"joints": joints, "frames": frames, "spans": spans}

    def inertias(self) -> np.ndarray:
        result = np.zeros((self.link_count, INERTIA_FIELDS))
        for index, link in enumerate(self.links):
            i = link.inertia
            result[index] = [
                link.mass,
                *link.center,
                i[0, 0],
                i[1, 1],
                i[2, 2],
                i[0, 1],
                i[0, 2],
                i[1, 2],
            ]
        return result

    def dof_parameters(self) -> np.ndarray:
        result = np.zeros((max(self.dof_count, 1), DOF_FIELDS))
        for index, link in enumerate(self.links):
            start = int(self.dof_starts[index])
            armature = link.dynamics.armature
            if link.actuator is not None:
                armature += (
                    link.actuator.gear**2 * link.actuator.motor.rotor_inertia
                )
            for dof in range(start, start + JOINT_DOF[link.joint]):
                result[dof, DOF_ARMATURE] = armature
                result[dof, DOF_DAMPING] = link.dynamics.damping
                result[dof, DOF_FRICTIONLOSS] = link.dynamics.frictionloss
                result[dof, DOF_STIFFNESS] = link.dynamics.stiffness
                result[dof, DOF_SPRINGREF] = link.dynamics.springref
                if link.limit is not None:
                    result[dof, DOF_LOWER], result[dof, DOF_UPPER] = link.limit
                    result[dof, DOF_LIMITED] = 1.0
        return result

    def actuators(self) -> np.ndarray:
        result = np.zeros((max(self.dof_count, 1), ACT_FIELDS))
        for index, link in enumerate(self.links):
            if link.actuator is None:
                continue
            dof = int(self.dof_starts[index])
            actuator = link.actuator
            motor = actuator.motor
            flags = 0
            row = result[dof]
            row[ACT_CONTROL] = int(motor.control)
            row[ACT_GEAR] = actuator.gear
            row[ACT_KP] = motor.kp
            row[ACT_KV] = motor.kv
            row[ACT_EFFORT] = min(motor.effort_limit, 1e30)
            if (
                motor.saturation is not None
                and motor.velocity_limit is not None
            ):
                row[ACT_SATURATION] = motor.saturation
                row[ACT_VELOCITY_LIMIT] = motor.velocity_limit
                flags |= ACT_HAS_DC
            if actuator.control_range is not None:
                row[ACT_LOW], row[ACT_HIGH] = actuator.control_range
                flags |= ACT_HAS_RANGE
            row[ACT_FLAGS] = flags
        return result

    def shape_arrays(self) -> dict[str, np.ndarray]:
        """Per shape its link, kind and material; its size; and its pose in the link frame."""
        count = max(len(self.shapes), 1)
        ints = np.zeros((count, 3), dtype=np.int32)
        geometry = np.zeros((count, 10))
        geometry[:, 6] = 1.0
        for index, shape in enumerate(self.shapes):
            ints[index] = [shape.link, int(shape.kind), shape.material]
            geometry[index, 0:3] = shape.size
            geometry[index, 3:6] = shape.position
            geometry[index, 6:10] = shape.rotation
        return {"shape_ints": ints, "shape_geometry": geometry}

    def material_array(self) -> np.ndarray:
        return material_rows(self.materials)

    def loop_arrays(self) -> dict[str, np.ndarray]:
        count = max(len(self.loops), 1)
        ints = np.zeros((count, 3), dtype=np.int32)
        frames = np.zeros((count, 14))
        frames[:, 3] = 1.0
        frames[:, 10] = 1.0
        for index, loop in enumerate(self.loops):
            ints[index] = [int(loop.kind), loop.link_a, loop.link_b]
            frames[index, 0:3] = loop.position_a
            frames[index, 3:7] = loop.rotation_a
            frames[index, 7:10] = loop.position_b
            frames[index, 10:14] = loop.rotation_b
        return {"loop_ints": ints, "loop_frames": frames}

    def rest_configuration(self) -> np.ndarray:
        """Every joint at its initial configuration, or at its rest frame (angles and offsets 0, identity rotations)."""
        q = np.zeros(max(self.config_count, 1))
        for index, link in enumerate(self.links):
            start = int(self.config_starts[index])
            if link.initial is not None:
                q[start : start + link.initial.size] = link.initial
                if link.joint in (JointType.BALL, JointType.FREE):
                    q[start : start + 4] /= np.linalg.norm(q[start : start + 4])
            elif link.joint in (JointType.BALL, JointType.FREE):
                q[start] = 1.0
        return q

    # ---- invariants --------------------------------------------------------------------------------------------------

    def validate(self) -> None:
        """Checks the invariants the kernels rely on; raises ValueError on the first one broken."""
        if not self.links:
            raise ValueError("a world template has at least one link")
        path: list[int] = []
        for index, link in enumerate(self.links):
            if not -1 <= link.parent < index:
                raise ValueError(
                    f"link {link.name!r} must come after its parent"
                )
            while path and path[-1] != link.parent:
                path.pop()
            if link.parent >= 0 and not path:
                raise ValueError(
                    f"link {link.name!r} breaks the depth-first order: a link outside its parent's subtree is between"
                )
            path.append(index)
            if link.joint is JointType.FREE and (
                link.parent != -1
                or np.any(link.rest_position != 0.0)
                or np.any(link.rest_rotation != IDENTITY_ROTATION)
            ):
                raise ValueError(
                    f"link {link.name!r} has a free joint below another link or off the world's origin"
                )
            if not link.mass >= 0.0 or not np.all(np.isfinite(link.inertia)):
                raise ValueError(
                    f"link {link.name!r} has a negative mass or an inertia that is not finite"
                )
            if not np.allclose(link.inertia, link.inertia.T, atol=1e-12):
                raise ValueError(
                    f"link {link.name!r} has an asymmetric inertia"
                )
            if np.linalg.eigvalsh(link.inertia).min() < -1e-12:
                raise ValueError(
                    f"link {link.name!r} has an inertia that is not positive semidefinite"
                )
            if JOINT_DOF[link.joint] > 0 and not self._carries_mass(index):
                raise ValueError(
                    f"link {link.name!r} moves but nothing it carries has mass"
                )
            if not abs(np.linalg.norm(link.rest_rotation) - 1.0) < 1e-9:
                raise ValueError(
                    f"link {link.name!r} has a rest rotation that is not a unit quaternion"
                )
            dynamics = link.dynamics
            values = (
                dynamics.armature,
                dynamics.damping,
                dynamics.frictionloss,
                dynamics.stiffness,
            )
            if not all(np.isfinite(value) and value >= 0.0 for value in values):
                raise ValueError(
                    f"link {link.name!r} has negative or infinite joint dynamics"
                )
            if dynamics.stiffness != 0.0 and JOINT_DOF[link.joint] != 1:
                raise ValueError(
                    f"link {link.name!r} has a spring on a joint of other than one degree of freedom"
                )
        for shape in self.shapes:
            if (
                not 0 <= shape.link < self.link_count
                or not 0 <= shape.material < len(self.materials)
            ):
                raise ValueError(
                    f"shape {shape.name!r} names a link or material that does not exist"
                )
        for loop in self.loops:
            if (
                not 0 <= loop.link_a < self.link_count
                or not -1 <= loop.link_b < self.link_count
            ):
                raise ValueError(
                    f"loop {loop.name!r} names a link that does not exist"
                )
        if self.dof_count == 0:
            raise ValueError(
                "a world template has at least one degree of freedom"
            )

    def _carries_mass(self, index: int) -> bool:
        """Whether the link or one below it has mass, so its joint's coordinates have inertia."""
        for other in range(index, self.link_count):
            link = other
            while link > index:
                link = self.links[link].parent
            if link == index and self.links[other].mass > 0.0:
                return True
        return False

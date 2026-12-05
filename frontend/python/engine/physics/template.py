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


class CouplingKind(enum.IntEnum):
    """What a coupling's polynomial relates: two one-dof joints' coordinates, or two tendons' lengths."""

    JOINT = 0
    TENDON = 1


# A soft constraint's fields in a row table: solref (2), then solimp (5); all 0 for a near-rigid row.
SOFT_FIELDS = 7


def soft_fields(solref, solimp) -> np.ndarray:
    """MuJoCo's soft constraint (`physics::SoftConstraint`) as a row table's fields, zeros without one; raises
    ValueError unless both or neither are given, in the ranges MuJoCo accepts."""
    fields = np.zeros(SOFT_FIELDS)
    if (solref is None) != (solimp is None):
        raise ValueError("a soft constraint takes both a solref and a solimp")
    if solref is None:
        return fields
    time, ratio = solref
    dmin, dmax, width, mid, power = solimp
    if not ((time > 0.0 and ratio > 0.0) or (time < 0.0 and ratio <= 0.0)):
        raise ValueError(
            "a solref is (timeconst, dampratio) or (-stiffness, -damping)"
        )
    if not (
        0.0 <= dmin <= 1.0
        and 0.0 <= dmax <= 1.0
        and width >= 0.0
        and 0.0 < mid < 1.0
        and power >= 1.0
    ):
        raise ValueError("a solimp lies outside MuJoCo's ranges")
    fields[0:2] = solref
    fields[2:7] = solimp
    return fields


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
    # Or MuJoCo's soft constraint (`physics::SoftConstraint`): `solref` (timeconst, dampratio) or (-stiffness,
    # -damping) and `solimp` (dmin, dmax, width, mid, power), both or neither.
    solref: tuple[float, float] | None = None
    solimp: tuple[float, float, float, float, float] | None = None
    # MuJoCo's `<option impratio>`: the soft constraint's friction rows are `impratio` times stiffer than its normal.
    impratio: float = 1.0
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

    def __post_init__(self) -> None:
        soft_fields(self.solref, self.solimp)
        if self.solref is None:
            return
        if self.stiffness > 0.0:
            raise ValueError(
                "a material is compliant by its stiffness or its soft constraint, not both"
            )
        if not self.impratio > 0.0:
            raise ValueError("an impratio is positive")

    @property
    def dissipation(self) -> float:
        """The Kelvin-Voigt time (s) of the material's stiffness."""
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
    # MuJoCo's soft constraint on its rows (`soft_fields`), as an MJCF equality's solref and solimp; none is near-rigid.
    solref: tuple[float, float] | None = None
    solimp: tuple[float, float, float, float, float] | None = None


@dataclass
class Tendon:
    """MuJoCo's fixed tendon: the length `offset + sum(coefficient * q)` over one-dof joints' coordinates, which a
    spring of `stiffness` holds within `spring` (lengths, a dead band where they differ), damped by `damping` and dry
    friction up to `frictionloss` along it, and `limit` bounds; `solref` and `solimp` soften the limit's rows."""

    joints: tuple[tuple[int, float], ...]  # (link, coefficient)
    offset: float = 0.0
    limit: tuple[float, float] | None = None
    stiffness: float = 0.0
    spring: tuple[float, float] = (0.0, 0.0)
    damping: float = 0.0
    frictionloss: float = 0.0
    solref: tuple[float, float] | None = None
    solimp: tuple[float, float, float, float, float] | None = None
    name: str = ""

    def coefficients(self, template: WorldTemplate) -> np.ndarray:
        """Its coefficient per dof of `template`."""
        row = np.zeros(template.dof_count)
        for link, coefficient in self.joints:
            row[template.dof_starts[link]] += coefficient
        return row


@dataclass
class Coupling:
    """MuJoCo's joint or tendon equality: `first`'s coordinate (or tendon length) from its value at the coordinates'
    zeros is `polynomial` (a0 .. a4) of `second`'s from its value there, or `a0` alone without a `second`. A joint
    coupling names one-dof links, a tendon coupling the template's tendons."""

    kind: CouplingKind
    first: int
    second: int = -1
    polynomial: tuple[float, float, float, float, float] = (
        0.0,
        1.0,
        0.0,
        0.0,
        0.0,
    )
    solref: tuple[float, float] | None = None
    solimp: tuple[float, float, float, float, float] | None = None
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
        self.tendons: list[Tendon] = []
        self.couplings: list[Coupling] = []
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
        solref=None,
        solimp=None,
    ) -> int:
        if (
            not 0 <= link_a < len(self.links)
            or not -1 <= link_b < len(self.links)
            or link_a == link_b
        ):
            raise ValueError(
                f"loop {name!r} joins links {link_a} and {link_b}, which are not two links"
            )
        soft_fields(solref, solimp)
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
                solref=None if solref is None else tuple(solref),
                solimp=None if solimp is None else tuple(solimp),
            )
        )
        return len(self.loops) - 1

    def add_tendon(self, joints, **settings) -> int:
        """A fixed tendon over `joints`, (link, coefficient) pairs of one-dof links; `settings` are `Tendon`'s."""
        self.tendons.append(
            Tendon(
                joints=tuple(
                    (int(link), float(coefficient))
                    for link, coefficient in joints
                ),
                **settings,
            )
        )
        return len(self.tendons) - 1

    def add_coupling(
        self, kind: CouplingKind, first: int, second: int = -1, **settings
    ) -> int:
        """An equality coupling `first` to `second`; `settings` are `Coupling`'s."""
        self.couplings.append(
            Coupling(
                kind=CouplingKind(kind), first=first, second=second, **settings
            )
        )
        return len(self.couplings) - 1

    def build(self, gravity=(0.0, 0.0, -GRAVITY)) -> WorldTemplate:
        template = WorldTemplate(
            links=list(self.links),
            shapes=list(self.shapes),
            loops=list(self.loops),
            materials=list(self.materials),
            gravity=_vector(gravity),
            tendons=list(self.tendons),
            couplings=list(self.couplings),
        )
        template.validate()
        return template


# Per loop: frame a's position and rotation on link a, frame b's on link b, then its soft constraint.
LOOP_SOFT = 14
LOOP_FRAME_FIELDS = LOOP_SOFT + SOFT_FIELDS
# Per tendon: its length at the coordinates' zeros, its spring's stiffness and dead band, its damping and dry
# friction, its limit (1 when limited, then lower and upper), the limit's soft constraint, and its reference weight
# (`reference.ReferenceWeights`, `tree_rows.topology_row` writes it).
TENDON_OFFSET = 0
TENDON_STIFFNESS = 1
TENDON_SPRING_LOW = 2
TENDON_SPRING_HIGH = 3
TENDON_DAMPING = 4
TENDON_FRICTIONLOSS = 5
TENDON_LIMITED = 6
TENDON_LOWER = 7
TENDON_UPPER = 8
TENDON_SOFT = 9
TENDON_WEIGHT = TENDON_SOFT + SOFT_FIELDS
TENDON_FIELDS = TENDON_WEIGHT + 1
# Per coupling: its polynomial's a0 .. a4, its soft constraint, then its reference weight, its sides' summed.
COUPLING_POLYNOMIAL = 0
COUPLING_SOFT = 5
COUPLING_WEIGHT = COUPLING_SOFT + SOFT_FIELDS
COUPLING_FIELDS = COUPLING_WEIGHT + 1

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
# The soft constraint's solref (2), solimp (5) and impratio; a zero timeconst is none.
MAT_SOLREF = 11
MAT_SOLIMP = 13
MAT_IMPRATIO = 18
MAT_FIELDS = 19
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
            *(material.solref or (0.0, 0.0)),
            *(material.solimp or (0.0,) * 5),
            material.impratio if material.solref else 0.0,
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
    tendons: list[Tendon] = field(default_factory=list)
    couplings: list[Coupling] = field(default_factory=list)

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
        frames = np.zeros((count, LOOP_FRAME_FIELDS))
        frames[:, 3] = 1.0
        frames[:, 10] = 1.0
        for index, loop in enumerate(self.loops):
            ints[index] = [int(loop.kind), loop.link_a, loop.link_b]
            frames[index, 0:3] = loop.position_a
            frames[index, 3:7] = loop.rotation_a
            frames[index, 7:10] = loop.position_b
            frames[index, 10:14] = loop.rotation_b
            frames[index, LOOP_SOFT : LOOP_SOFT + SOFT_FIELDS] = soft_fields(
                loop.solref, loop.solimp
            )
        return {"loop_ints": ints, "loop_frames": frames}

    def tendon_arrays(self) -> dict[str, np.ndarray]:
        """Per tendon its coefficient per dof, and its fields (`TENDON_*`)."""
        count = max(len(self.tendons), 1)
        coefficients = np.zeros((count, max(self.dof_count, 1)))
        fields = np.zeros((count, TENDON_FIELDS))
        for index, tendon in enumerate(self.tendons):
            coefficients[index, : self.dof_count] = tendon.coefficients(self)
            row = fields[index]
            row[TENDON_OFFSET] = tendon.offset
            row[TENDON_STIFFNESS] = tendon.stiffness
            row[TENDON_SPRING_LOW], row[TENDON_SPRING_HIGH] = tendon.spring
            row[TENDON_DAMPING] = tendon.damping
            row[TENDON_FRICTIONLOSS] = tendon.frictionloss
            if tendon.limit is not None:
                row[TENDON_LIMITED] = 1.0
                row[TENDON_LOWER], row[TENDON_UPPER] = tendon.limit
            row[TENDON_SOFT : TENDON_SOFT + SOFT_FIELDS] = soft_fields(
                tendon.solref, tendon.solimp
            )
        return {"tendons": coefficients, "tendon_fields": fields}

    def coupling_arrays(self) -> dict[str, np.ndarray]:
        """Per coupling the dof coefficients of its first side's value, then of its second's (`x`), so that its
        constraint is `first . q - poly(second . q) = 0`; and its fields (`COUPLING_*`)."""
        count = max(len(self.couplings), 1)
        sides = np.zeros((count, 2, max(self.dof_count, 1)))
        fields = np.zeros((count, COUPLING_FIELDS))
        for index, coupling in enumerate(self.couplings):
            for side, which in enumerate((coupling.first, coupling.second)):
                if which < 0:
                    continue
                if coupling.kind is CouplingKind.JOINT:
                    sides[index, side, self.dof_starts[which]] = 1.0
                else:
                    sides[index, side, : self.dof_count] = self.tendons[
                        which
                    ].coefficients(self)
            fields[index, COUPLING_POLYNOMIAL : COUPLING_POLYNOMIAL + 5] = (
                coupling.polynomial
            )
            if coupling.second < 0:
                fields[
                    index, COUPLING_POLYNOMIAL + 1 : COUPLING_POLYNOMIAL + 5
                ] = 0.0
            fields[index, COUPLING_SOFT : COUPLING_SOFT + SOFT_FIELDS] = (
                soft_fields(coupling.solref, coupling.solimp)
            )
        return {"couplings": sides, "coupling_fields": fields}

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
        for tendon in self.tendons:
            if not tendon.joints or any(
                not 0 <= link < self.link_count
                or JOINT_DOF[self.links[link].joint] != 1
                or not np.isfinite(coefficient)
                for link, coefficient in tendon.joints
            ):
                raise ValueError(
                    f"tendon {tendon.name!r} runs over a link that is not a one-dof joint's, or by no finite coefficient"
                )
            values = (tendon.stiffness, tendon.damping, tendon.frictionloss)
            if not all(np.isfinite(value) and value >= 0.0 for value in values):
                raise ValueError(
                    f"tendon {tendon.name!r} has negative or infinite dynamics"
                )
            if not tendon.spring[0] <= tendon.spring[1] or (
                tendon.limit is not None
                and not tendon.limit[0] < tendon.limit[1]
            ):
                raise ValueError(
                    f"tendon {tendon.name!r} has a spring or limit whose lower side is not below its upper"
                )
            soft_fields(tendon.solref, tendon.solimp)
        for coupling in self.couplings:
            count = (
                self.link_count
                if coupling.kind is CouplingKind.JOINT
                else len(self.tendons)
            )
            sides = (coupling.first,) + (
                (coupling.second,) if coupling.second != -1 else ()
            )
            for which in sides:
                if not 0 <= which < count or (
                    coupling.kind is CouplingKind.JOINT
                    and JOINT_DOF[self.links[which].joint] != 1
                ):
                    raise ValueError(
                        f"coupling {coupling.name!r} names a joint that is not one-dof or a tendon that does not exist"
                    )
            if coupling.first == coupling.second or not np.all(
                np.isfinite(coupling.polynomial)
            ):
                raise ValueError(
                    f"coupling {coupling.name!r} couples a side to itself or by a polynomial that is not finite"
                )
            soft_fields(coupling.solref, coupling.solimp)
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

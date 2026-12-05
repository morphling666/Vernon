"""Free bodies and shapes in pools, for objects whose rows are not known at cook time (architecture.md 3.1, 3.4).

A free body's coordinates are a free joint's (`template.py`): `q` is its rotation (w, x, y, z) then its origin, and
`v` its angular velocity then its origin's velocity, all along world axes. Its kernels run a lane per row; a later
stage solves the constraints between `predict_bodies` and `integrate_bodies`, which take the solved velocity.

A shape is attached to a body by the body's row, or to its world when the row is -1. The `Scene` keeps that row
current when the bodies compact.

A scene's articulations (`Scene.add_articulation`) each take a row of its articulation rows (`tree_rows.py`) and a
proxy row per link in the body pool, which carries the link's shapes: the rows' kinematics poses it each substep
(`articulated.pose_links`), and the free body kernels pass over it.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated

import numpy as np
import vernon_dsl as vd

from .broadphase import (
    ALL_PAIRS_LIMIT,
    APART,
    BroadPhase,
    PairBuffer,
    ShapeRows,
    StaticTree,
    build_static_tree,
    static_boxes,
    triangle_boxes,
    triangle_leaf,
)
from .deformable_pool import DeformableBlock, DeformablePool
from .elements import TET_FIELDS
from .hulls import Hull, cook_hull
from .kernels import (
    SET_ABSOLUTE_TOLERANCE,
    SET_FRAME_STEP,
    SET_NEWTON_ITERATIONS,
    SET_RELATIVE_TOLERANCE,
    SET_SEARCH_ITERATIONS,
    SET_SEARCH_TOLERANCE,
    SET_SLEEP_SPEED,
    SET_SLEEP_SPIN,
    SET_SLEEP_TIME,
    SET_STEP,
    SETTINGS,
)
from .narrowphase import (
    FACE,
    MANIFOLD_POINTS,
    POINT_FIELDS,
    POINT_NORMAL,
    SDF_SLOTS,
    ContactBuffer,
    HullTable,
    NarrowPhase,
    SdfTable,
    SurfaceTriangles,
    slot_count,
)
from .pools import Column, Handle, Pool
from .sdf import RESOLUTION, SdfShape, cook_sdf_shape, pack_sdfs
from .solids import (
    SOLID_GROUP,
    Solid,
    SolidElements,
    check_promotable,
    solid_table,
    surface_vertices,
)
from .spatial import (
    REAL,
    congruent,
    device_real,
    quaternion_matrix,
    quaternion_product,
)
from .surfaces import (
    heightmap_triangles,
    mesh_triangles,
    placed,
    plane_rotation,
    triangle_rows,
)
from .template import (
    GRAVITY,
    IDENTITY_ROTATION,
    NO_SENSORS,
    PARTICLE,
    Material,
    SensorOptions,
    ShapeKind,
    WorldTemplate,
    material_rows,
)
from .tree_rows import ArticulationRows, RowLayout, placeholder
from .vbd import TETS

BODY_LANES = 64
STATIC = -1
# The SDF pairs the contact buffer makes room for when the first SDF shape is attached; `grow_sdf_pairs` grows it.
SDF_PAIR_CAPACITY = 16


@vd.params
class BodyState:
    # Rotation (w, x, y, z), then origin, along world axes.
    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read_write]
    # Angular velocity, then the origin's velocity, along world axes.
    v: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write]
    # The time the body has rested, and 1 while its island sleeps (`islands.settle_islands`).
    rest: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    asleep: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


@dataclass(frozen=True)
class SleepOptions:
    """An island sleeps once every body in it has rested for `time`: its center slower than `speed` and its spin
    below `spin`. A `time` of 0 never sleeps."""

    time: float = 0.5
    speed: float = 0.05
    spin: float = 0.05


@dataclass(frozen=True)
class SolverOptions:
    """The SAP solves' Newton iterations and convergence tolerances, and their line searches'."""

    newton_iterations: int = 100
    relative_tolerance: float = 1e-6
    absolute_tolerance: float = 1e-14
    search_iterations: int = 100
    search_tolerance: float = 1e-8

    @staticmethod
    def for_real(real) -> SolverOptions:
        if real is vd.f64:
            return SolverOptions()
        return SolverOptions(
            newton_iterations=20,
            relative_tolerance=1e-4,
            absolute_tolerance=1e-7,
            search_iterations=30,
            search_tolerance=1e-4,
        )


@vd.params
class BodyModel:
    # Mass, center of mass in the body frame, then the rotational inertia about the center along the body axes: xx,
    # yy, zz, xy, xz, yz (template.INERTIA_FIELDS).
    inertia: vd.TensorView[REAL, (vd.dyn, 10), vd.read]
    # A torque and a force at the center of mass, along world axes.
    wrench: vd.TensorView[REAL, (vd.dyn, 6), vd.read]
    world: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    active: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    # A link proxy's articulation (its world in the articulations' batch) and link; -1 for a free body, PARTICLE for
    # a particle.
    link: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]


@vd.func
def symmetric_inverse(m):
    """The inverse of a symmetric positive definite 3x3 `m`, by cofactors."""
    c00 = m[1, 1] * m[2, 2] - m[1, 2] * m[1, 2]
    c01 = m[0, 2] * m[1, 2] - m[0, 1] * m[2, 2]
    c02 = m[0, 1] * m[1, 2] - m[0, 2] * m[1, 1]
    c11 = m[0, 0] * m[2, 2] - m[0, 2] * m[0, 2]
    c12 = m[0, 1] * m[0, 2] - m[0, 0] * m[1, 2]
    c22 = m[0, 0] * m[1, 1] - m[0, 1] * m[0, 1]
    s = 1.0 / (m[0, 0] * c00 + m[0, 1] * c01 + m[0, 2] * c02)
    return vd.Matrix(
        [
            [s * c00, s * c01, s * c02],
            [s * c01, s * c11, s * c12],
            [s * c02, s * c12, s * c22],
        ]
    )


@vd.kernel(workgroup_size=(BODY_LANES, 1, 1))
def predict_bodies(
    state: BodyState,
    model: BodyModel,
    free: vd.TensorView[REAL, (vd.dyn, 6), vd.write],
    gravity: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The velocity a body reaches over the substep under gravity, its wrench and its gyroscopic torque, with no
    constraints: the explicit step of the free joint's equations of motion, as the articulation predict takes it."""
    i = gid[0]
    if i < count:
        if model.active[i] != 0 and model.link[i, 0] < 0:
            h = settings[SET_STEP]
            q = state.q[i]
            v = state.v[i]
            props = model.inertia[i]
            wrench = model.wrench[i]
            rotation = quaternion_matrix(q[0:4])
            mass = props[0]
            center = rotation @ props[1:4]
            local = vd.Matrix(
                [
                    [props[4], props[7], props[8]],
                    [props[7], props[5], props[9]],
                    [props[8], props[9], props[6]],
                ]
            )
            inertia = congruent(rotation, local)
            spin = v[0:3]
            angular = symmetric_inverse(inertia) @ (
                wrench[0:3] - vd.cross(spin, inertia @ spin)
            )
            # The origin's acceleration from the center's: a_o = a_c - alpha x c - w x (w x c).
            center_acceleration = wrench[3:6] / mass + gravity[model.world[i]]
            linear = (
                center_acceleration
                - vd.cross(angular, center)
                - vd.cross(spin, vd.cross(spin, center))
            )
            turned = spin + h * angular
            if model.link[i, 0] == PARTICLE:
                turned = vd.tensor.zeros(REAL, (3,))
            free[i] = vd.Vector([turned, v[3:6] + h * linear])


@vd.kernel(workgroup_size=(BODY_LANES, 1, 1))
def integrate_bodies(
    state: BodyState,
    model: BodyModel,
    velocity: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Takes the substep's solved `velocity` and moves the pose by it, as the articulation integrates a free joint; a
    sleeping body keeps its pose, and a particle its rotation."""
    i = gid[0]
    if i < count:
        if model.active[i] != 0 and model.link[i, 0] < 0:
            v = velocity[i]
            if state.asleep[i] == 0:
                h = settings[SET_STEP]
                q = state.q[i]
                turned = q[0:4]
                if model.link[i, 0] != PARTICLE:
                    spin = vd.Vector([0.0, v[0], v[1], v[2]])
                    turned = vd.normalize(
                        turned + 0.5 * h * quaternion_product(spin, turned)
                    )
                state.q[i] = vd.Vector([turned, q[4:7] + h * v[3:6]])
            state.v[i] = v


def body_columns(real) -> dict[str, Column]:
    return {
        "q": Column(real, (7,), np.array([*IDENTITY_ROTATION, 0.0, 0.0, 0.0])),
        "v": Column(real, (6,)),
        "inertia": Column(real, (10,)),
        "wrench": Column(real, (6,)),
        # The substep's velocity without constraints, which the solve starts from.
        "free": Column(real, (6,)),
        "rest": Column(real),
        "asleep": Column(vd.i32),
        "link": Column(vd.i32, (2,), np.array([-1, -1])),
    }


def shape_columns(real) -> dict[str, Column]:
    return {
        # The body's row, or STATIC for a shape fixed in its world.
        "body": Column(vd.i32, (), STATIC),
        "kind": Column(vd.i32),
        "material": Column(vd.i32),
        # A collision group bit set, the groups it collides with, and on a link its parent link or `APART`
        # (broadphase.py `ShapeRows.filter`).
        "filter": Column(vd.i32, (3,), np.array([1, -1, -1])),
        # Size (template.Shape), then position and rotation (w, x, y, z) in the body's frame, or the world's.
        "geometry": Column(
            real, (10,), np.array([0.0] * 6 + [*IDENTITY_ROTATION])
        ),
        # A HULL shape's hull, by `Scene.add_hull`'s number, else -1.
        "hull": Column(vd.i32, (), -1),
        # An SDF shape's field, by `Scene.add_sdf`'s number, else -1.
        "sdf": Column(vd.i32, (), -1),
        # 1 when the step reports its contacts (`Scene.report_contacts`).
        "report": Column(vd.i32),
    }


SHAPE_SIZES = {
    ShapeKind.SPHERE: 1,
    ShapeKind.CAPSULE: 2,
    ShapeKind.CYLINDER: 2,
    ShapeKind.BOX: 3,
    ShapeKind.PLANE: 0,
    ShapeKind.MESH: 0,
}
STATIC_KINDS = (ShapeKind.PLANE, ShapeKind.MESH)


def _numpy(real) -> type:
    return {vd.f64: np.float64, vd.f32: np.float32}[real]


class Scene:
    """Free bodies, shapes and articulations of `worlds` worlds in pools, stepped by `FreeMotion` or, with contact,
    by `islands.ContactStep`. The contact buffer holds `sdf_pair_capacity` SDF pairs, `SDF_PAIR_CAPACITY` from the
    first SDF shape when 0. `articulation_classes` are the articulation rows' classes as (lanes, rows)
    (`tree_rows.RowLayout`); none for a scene without articulations. `articulation_sensors` are the IMUs and the
    height rays a row takes at most."""

    def __init__(
        self,
        worlds: int,
        *,
        real=None,
        capacity: int = 64,
        pair_capacity: int = 256,
        sdf_pair_capacity: int = 0,
        gravity=(0.0, 0.0, -GRAVITY),
        articulation_classes: tuple[tuple[int, int], ...] = (),
        articulation_sensors: tuple[int, int] = (0, 0),
    ) -> None:
        real = device_real(real)
        if worlds < 1:
            raise ValueError("a scene has at least one world")
        self.worlds = int(worlds)
        self.real = real
        self.dtype = _numpy(real)
        self.bodies = Pool(body_columns(real), capacity)
        self.shapes = Pool(shape_columns(real), capacity)
        self._gravity_rows = np.broadcast_to(
            np.asarray(gravity, dtype=np.float64), (self.worlds, 3)
        )
        self.gravity = vd.storage.from_numpy(
            np.ascontiguousarray(self._gravity_rows, dtype=self.dtype)
        )
        self.settings = vd.storage.zeros(dtype=real, shape=(SETTINGS,))
        self.solver = SolverOptions.for_real(real)
        # Written to the settings by `write_settings`.
        self.sleep = SleepOptions()
        # A shape names its material by its row here; row 0 is the default material.
        self._materials: list[Material] = [Material()]
        self.materials = self._material_table()
        # The contact step's cones, their impulses and its stats, allocated by `step_arguments` for the pair buffer
        # and materials.
        self.cones = None
        self.impulses = None
        self.link_cones = None
        self.contact_stats = None
        # Per live shape slot, its body's handle, or None for a static shape.
        self._shape_body: dict[int, Handle | None] = {}
        # Per mesh shape slot its triangles' world corners and active edge bits.
        self._surfaces: dict[int, tuple[np.ndarray, np.ndarray]] = {}
        # Rebuilt by `static_tree` after a static shape is attached or despawned, or the shapes compact, with the
        # surface table its triangle leaves index.
        self._static_tree: StaticTree | None = None
        self._surface_table: SurfaceTriangles | None = None
        self._owners = np.zeros(0, dtype=np.int64)
        # Hulls are never removed, so a shape's hull number stays valid; the table uploads after a hull is added.
        self._hulls: list[Hull] = []
        self._hull_table: HullTable | None = None
        # Fields are never removed either, and upload likewise.
        self._sdfs: list[SdfShape] = []
        self._sdf_table: SdfTable | None = None
        self.pairs = self._pair_buffer(pair_capacity)
        self.contacts = self._contact_buffer(
            self.pair_capacity, sdf_pair_capacity
        )
        # Per shape row its box over the last broadphase's step (low, high).
        self.bounds: vd.storage.TensorStorage | None = None
        # The articulation rows, and per live row its links' proxy bodies; the proxies' rows upload to `link_rows`
        # when they change.
        self.articulations: ArticulationRows | None = None
        if articulation_classes:
            imus, rays = articulation_sensors
            self.articulations = ArticulationRows(
                RowLayout(
                    real, tuple(articulation_classes), imus=imus, rays=rays
                )
            )
        self._links: dict[int, list[Handle]] = {}
        self._link_rows: vd.storage.TensorStorage | None = None
        # The promoted solids, and their tets' device table over the body rows, rebuilt by `solid_elements` after a
        # solid is promoted or despawned, the bodies compact or the pool grows.
        self._solids: list[Solid] = []
        self._solid_table: SolidElements | None = None
        self._solid_capacity = 0

    # ---- objects -----------------------------------------------------------------------------------------------------

    def spawn_body(
        self,
        world: int,
        *,
        mass: float,
        inertia,
        center=(0.0, 0.0, 0.0),
        position=(0.0, 0.0, 0.0),
        rotation=IDENTITY_ROTATION,
        spin=(0.0, 0.0, 0.0),
        velocity=(0.0, 0.0, 0.0),
    ) -> Handle:
        """A body of `mass` with rotational `inertia` (3x3 or its diagonal) about its `center` in the body frame;
        `velocity` is its origin's."""
        self._check_world(world)
        if not mass > 0.0:
            raise ValueError("a free body has a positive mass")
        inertia = np.asarray(inertia, dtype=np.float64)
        if inertia.shape == (3,):
            inertia = np.diag(inertia)
        if (
            inertia.shape != (3, 3)
            or not np.allclose(inertia, inertia.T)
            or np.linalg.eigvalsh(inertia).min() <= 0
        ):
            raise ValueError(
                "a free body's rotational inertia is symmetric positive definite"
            )
        rotation = np.asarray(rotation, dtype=np.float64)
        rotation = rotation / np.linalg.norm(rotation)
        props = [
            mass,
            *center,
            inertia[0, 0],
            inertia[1, 1],
            inertia[2, 2],
            inertia[0, 1],
            inertia[0, 2],
            inertia[1, 2],
        ]
        return self.bodies.spawn(
            world,
            q=[*rotation, *position],
            v=[*spin, *velocity],
            inertia=props,
            wrench=np.zeros(6),
            free=np.zeros(6),
        )

    def spawn_particle(
        self,
        world: int,
        *,
        mass: float,
        position=(0.0, 0.0, 0.0),
        rotation=IDENTITY_ROTATION,
        velocity=(0.0, 0.0, 0.0),
    ) -> Handle:
        """A particle of `mass` at `position`: it moves without turning, keeping `rotation`, and its shapes' frame is
        its center of mass."""
        self._check_world(world)
        if not mass > 0.0:
            raise ValueError("a particle has a positive mass")
        rotation = np.asarray(rotation, dtype=np.float64)
        rotation = rotation / np.linalg.norm(rotation)
        return self.bodies.spawn(
            world,
            q=[*rotation, *position],
            v=[0.0, 0.0, 0.0, *velocity],
            inertia=[mass, 0.0, 0.0, 0.0, mass, mass, mass, 0.0, 0.0, 0.0],
            wrench=np.zeros(6),
            free=np.zeros(6),
            link=[PARTICLE, -1],
        )

    def promote_solid(
        self,
        world: int,
        pool: DeformablePool,
        handle: DeformableBlock,
        *,
        radius: float,
        material: int = 0,
    ) -> Solid:
        """The tet deformable of `handle` in `pool` as a soft solid the islands solve (`solids.py`): a particle per
        deformable particle with its lumped mass, position and velocity, and a sphere of `radius` on each surface
        vertex. It leaves the pool."""
        check_promotable(pool, handle)
        if not radius > 0.0:
            raise ValueError(
                "a promoted solid's spheres have a positive radius"
            )
        tets = pool.corners(handle, TETS)
        records = pool.records(handle, TETS)[:, :TET_FIELDS]
        particles = tuple(
            self.spawn_particle(
                world, mass=1.0 / inverse, position=position, velocity=velocity
            )
            for position, velocity, inverse in zip(
                pool.positions(handle),
                pool.velocities(handle),
                pool.inverse_masses(handle),
                strict=True,
            )
        )
        pool.despawn(handle)
        for vertex in surface_vertices(tets):
            self.attach_shape(
                particles[vertex],
                ShapeKind.SPHERE,
                [radius],
                material=material,
                group=SOLID_GROUP,
                mask=~SOLID_GROUP,
            )
        solid = Solid(particles, tets, records)
        self._solids.append(solid)
        self._solid_table = None
        return solid

    def despawn_solid(self, solid: Solid) -> None:
        """Despawns a promoted solid's particles and their spheres."""
        self._solids.remove(solid)
        self._solid_table = None
        for particle in solid.particles:
            self.despawn_body(particle)

    def solid_elements(self) -> tuple[SolidElements, int]:
        """The promoted solids' tets over the current body rows (`solids.SolidElements`), and how many."""
        capacity = self.bodies.capacity
        if self._solid_table is None or self._solid_capacity != capacity:
            corners = [
                np.array(
                    [self.bodies.row(particle) for particle in solid.particles]
                )[solid.tets]
                for solid in self._solids
            ]
            records = [solid.records for solid in self._solids]
            self._solid_table = solid_table(
                self.real,
                capacity,
                np.concatenate(corners) if corners else np.zeros((0, 4)),
                np.concatenate(records) if records else np.zeros((0, 0)),
            )
            self._solid_capacity = capacity
        return self._solid_table, sum(
            solid.tets.shape[0] for solid in self._solids
        )

    def add_articulation(
        self,
        template: WorldTemplate,
        world: int,
        *,
        q=None,
        v=None,
        sensors: SensorOptions = NO_SENSORS,
        self_collision: bool = False,
    ) -> Handle:
        """An articulation of `template` in `world` at configuration `q` and velocity `v` (its rest configuration
        and 0 by default) with `sensors`: a row of the articulation rows, and a proxy body per link carrying the
        template's shapes, which touch the pools' shapes and other articulations'. With `self_collision` its links
        touch each other too, but never a link its parent. Its own ground is not stepped; the scene's shapes are its
        ground."""
        self._check_world(world)
        if self.articulations is None:
            raise ValueError("the scene was made without articulation classes")
        handle = self.articulations.add(
            template, self._gravity_rows[world], q=q, v=v, sensors=sensors
        )
        row = handle.slot
        materials = [
            self.material_row(material) for material in template.materials
        ]
        links = self.bodies.spawn_many(
            np.full(template.link_count, world),
            inertia=template.inertias(),
            link=np.stack(
                [
                    np.full(template.link_count, row),
                    np.arange(template.link_count),
                ],
                axis=1,
            ),
        )
        for shape in template.shapes:
            parent = template.links[shape.link].parent
            self._spawn_shape(
                links[shape.link],
                shape.kind,
                shape.size[: SHAPE_SIZES[shape.kind]],
                None,
                shape.position,
                shape.rotation,
                materials[shape.material],
                shape.group,
                shape.mask,
                parent=parent if self_collision else APART,
            )
        self._links[row] = links
        self._link_rows = None
        self.wake_world(world)
        return handle

    def remove_articulation(self, articulation: Handle) -> None:
        """Removes the articulation, its proxies and their shapes; its row is free for the next one."""
        row = (
            self.articulations.row(articulation)
            if self.articulations is not None
            else None
        )
        if row is None:
            raise KeyError(f"{articulation} does not name a live articulation")
        links = self._links.pop(row)
        world = self.bodies.world(links[0])
        for shape in self.shapes.handles():
            if self._shape_body[shape.slot] in links:
                self.despawn_shape(shape)
        for link in links:
            self.bodies.despawn(link)
        self.articulations.remove(articulation)
        self._link_rows = None
        self.wake_world(world)

    def articulation_state(
        self, articulation: Handle
    ) -> tuple[np.ndarray, np.ndarray]:
        """The articulation's configuration and velocity (a readback)."""
        row = self.articulations.row(articulation)
        template = self.articulations.templates[row]
        q = self.articulations.state.q.to_numpy()[row, : template.config_count]
        v = self.articulations.state.v.to_numpy()[row, : template.dof_count]
        return q.astype(np.float64), v.astype(np.float64)

    def material_row(self, material: Material) -> int:
        """The row of `material`, added if the scene has no equal one."""
        if material in self._materials:
            return self._materials.index(material)
        return self.add_material(material)

    def link_rows(self) -> vd.storage.TensorStorage:
        """Per articulation row its links' proxy rows, -1 past its links, uploaded when they last changed."""
        if self._link_rows is None:
            layout = self._tree_rows().layout
            rows = np.full((layout.worlds, layout.sizes["links"]), -1, np.int32)
            for row, links in self._links.items():
                rows[row, : len(links)] = [
                    self.bodies.row(link) for link in links
                ]
            self._link_rows = vd.storage.from_numpy(rows)
        return self._link_rows

    def _tree_rows(self) -> ArticulationRows:
        return (
            self.articulations
            if self.articulations is not None
            else placeholder(self.real)
        )

    def attach_shape(
        self,
        body: Handle | None,
        kind: ShapeKind,
        size,
        *,
        world: int | None = None,
        position=(0.0, 0.0, 0.0),
        rotation=IDENTITY_ROTATION,
        material: int = 0,
        group: int = 1,
        mask: int = -1,
    ) -> Handle:
        """A shape on `body`, or fixed in `world` when `body` is None."""
        if kind == ShapeKind.TRIANGLE or (
            body is not None and kind in STATIC_KINDS
        ):
            raise ValueError(
                f"a {ShapeKind(kind).name} shape is static; attach_plane, attach_mesh and attach_heightmap"
            )
        if kind == ShapeKind.HULL:
            raise ValueError("a hull attaches by attach_hull")
        if kind == ShapeKind.SDF:
            raise ValueError("a field attaches by attach_sdf")
        size = np.asarray(size, dtype=np.float64).reshape(-1)
        if size.size != SHAPE_SIZES[ShapeKind(kind)] or not np.all(size > 0.0):
            raise ValueError(
                f"a {ShapeKind(kind).name} shape needs {SHAPE_SIZES[ShapeKind(kind)]} positive sizes"
            )
        return self._spawn_shape(
            body, kind, size, world, position, rotation, material, group, mask
        )

    def add_material(self, material: Material) -> int:
        """Adds `material` for shapes to name, and returns its row."""
        self._materials.append(material)
        self.materials = self._material_table()
        self.cones = None
        return len(self._materials) - 1

    def _material_table(self) -> vd.storage.TensorStorage:
        return vd.storage.from_numpy(
            np.ascontiguousarray(
                material_rows(self._materials), dtype=self.dtype
            )
        )

    @property
    def cone_size(self) -> int:
        """The rows of the largest contact cone the materials make (`kernels.CONE_SIZE`)."""
        rows = 3
        if any(
            material.torsional_friction > 0.0 for material in self._materials
        ):
            rows += 1
        if any(material.rolling_friction > 0.0 for material in self._materials):
            rows += 2
        return rows

    def add_hull(self, points) -> int:
        """Cooks the convex hull of `points` for `attach_hull`, and returns its number."""
        self._hulls.append(cook_hull(points))
        self._hull_table = None
        return len(self._hulls) - 1

    def hull(self, number: int) -> Hull:
        return self._hulls[number]

    def add_sdf(
        self,
        vertices,
        faces,
        *,
        resolution: int = RESOLUTION,
        band: float | None = None,
    ) -> int:
        """Cooks the signed distance field and surface points of a closed mesh, and returns its number."""
        return self.add_sdf_shape(
            cook_sdf_shape(vertices, faces, resolution=resolution, band=band)
        )

    def add_sdf_shape(self, shape: SdfShape) -> int:
        """Adds a cooked field for `attach_sdf`, and returns its number."""
        shape.validate()
        self._sdfs.append(shape)
        self._sdf_table = None
        return len(self._sdfs) - 1

    def sdf(self, number: int) -> SdfShape:
        return self._sdfs[number]

    def attach_hull(
        self,
        body: Handle | None,
        hull: int,
        *,
        world: int | None = None,
        position=(0.0, 0.0, 0.0),
        rotation=IDENTITY_ROTATION,
        material: int = 0,
        group: int = 1,
        mask: int = -1,
    ) -> Handle:
        """Hull number `hull` on `body`, or fixed in `world` when `body` is None, placed by its pose."""
        if not 0 <= hull < len(self._hulls):
            raise ValueError(f"hull {hull} was not added")
        extent = self._hulls[hull].extent
        return self._spawn_shape(
            body,
            ShapeKind.HULL,
            extent,
            world,
            position,
            rotation,
            material,
            group,
            mask,
            hull=hull,
        )

    def attach_sdf(
        self,
        body: Handle | None,
        sdf: int,
        *,
        world: int | None = None,
        position=(0.0, 0.0, 0.0),
        rotation=IDENTITY_ROTATION,
        material: int = 0,
        group: int = 1,
        mask: int = -1,
    ) -> Handle:
        """Field number `sdf` on `body`, or fixed in `world` when `body` is None, placed by its pose. The first one
        gives the contact buffer room for SDF pairs."""
        if not 0 <= sdf < len(self._sdfs):
            raise ValueError(f"field {sdf} was not added")
        extent = self._sdfs[sdf].extent
        if self.sdf_pair_capacity == 0:
            self.contacts = self._contact_buffer(
                self.pair_capacity, SDF_PAIR_CAPACITY
            )
            self.cones = None
        return self._spawn_shape(
            body,
            ShapeKind.SDF,
            extent,
            world,
            position,
            rotation,
            material,
            group,
            mask,
            sdf=sdf,
        )

    def _spawn_shape(
        self,
        body,
        kind,
        size,
        world,
        position,
        rotation,
        material,
        group,
        mask,
        *,
        hull=-1,
        sdf=-1,
        parent=-1,
    ) -> Handle:
        if not 0 <= material < len(self._materials):
            raise ValueError(f"material {material} was not added")
        if body is None:
            if world is None:
                raise ValueError("a static shape names its world")
            self._check_world(world)
            row = STATIC
        else:
            row = self.bodies.row(body)
            body_world = self.bodies.world(body)
            if world is not None and world != body_world:
                raise ValueError("a shape is in its body's world")
            world = body_world
        padded = np.zeros(3)
        padded[: size.size] = size
        rotation = np.asarray(rotation, dtype=np.float64)
        handle = self.shapes.spawn(
            world,
            body=row,
            kind=int(kind),
            material=material,
            filter=[group, mask, parent],
            geometry=[
                *padded,
                *position,
                *(rotation / np.linalg.norm(rotation)),
            ],
            hull=hull,
            sdf=sdf,
        )
        self._shape_body[handle.slot] = body
        if body is None:
            self._static_tree = None
        self.wake_world(world)
        return handle

    def attach_plane(
        self,
        world: int,
        normal=(0.0, 0.0, 1.0),
        point=(0.0, 0.0, 0.0),
        *,
        material: int = 0,
        group: int = 1,
        mask: int = -1,
    ) -> Handle:
        """The solid below the plane through `point` normal to `normal`, fixed in `world`."""
        return self.attach_shape(
            None,
            ShapeKind.PLANE,
            (),
            world=world,
            position=point,
            rotation=plane_rotation(normal),
            material=material,
            group=group,
            mask=mask,
        )

    def attach_mesh(
        self,
        world: int,
        positions,
        triangles,
        *,
        position=(0.0, 0.0, 0.0),
        rotation=IDENTITY_ROTATION,
        material: int = 0,
        group: int = 1,
        mask: int = -1,
    ) -> Handle:
        """A static triangle mesh: `positions` in its frame and `triangles` naming them, ccw about their outward
        normals."""
        corners, active = mesh_triangles(positions, triangles)
        return self._attach_surface(
            world, corners, active, position, rotation, material, group, mask
        )

    def attach_heightmap(
        self,
        world: int,
        heights,
        cell,
        *,
        position=(0.0, 0.0, 0.0),
        rotation=IDENTITY_ROTATION,
        material: int = 0,
        group: int = 1,
        mask: int = -1,
    ) -> Handle:
        """A static heightmap, as `geometry::Heightmap`: `heights` rows along y and columns along x, `cell` the
        spacing along x and y, centered on `position`."""
        corners, active = heightmap_triangles(heights, cell)
        return self._attach_surface(
            world, corners, active, position, rotation, material, group, mask
        )

    def _attach_surface(
        self, world, corners, active, position, rotation, material, group, mask
    ) -> Handle:
        handle = self.attach_shape(
            None,
            ShapeKind.MESH,
            (),
            world=world,
            position=position,
            rotation=rotation,
            material=material,
            group=group,
            mask=mask,
        )
        self._surfaces[handle.slot] = (
            placed(corners, position, rotation),
            active,
        )
        return handle

    def despawn_shape(self, shape: Handle) -> None:
        self.wake_world(self.shapes.world(shape))
        self.shapes.despawn(shape)
        self._surfaces.pop(shape.slot, None)
        if self._shape_body.pop(shape.slot) is None:
            self._static_tree = None

    def despawn_body(self, body: Handle) -> None:
        """Despawns the body and the shapes on it."""
        self.bodies.row(body)
        if any(body in links for links in self._links.values()):
            raise ValueError("a link's proxy body goes with its articulation")
        if any(body in solid.particles for solid in self._solids):
            raise ValueError(
                "a solid's particle goes with its solid (despawn_solid)"
            )
        for shape in self.shapes.handles():
            if self._shape_body[shape.slot] == body:
                self.despawn_shape(shape)
        self.wake_world(self.bodies.world(body))
        self.bodies.despawn(body)

    def shape_body(self, shape: Handle) -> Handle | None:
        """The body the shape is on, None for a static shape."""
        self.shapes.row(shape)
        return self._shape_body[shape.slot]

    def shape_material(self, shape: Handle) -> Material:
        row = self.shapes.row(shape)
        return self._materials[
            int(self.shapes.storages["material"].to_numpy()[row])
        ]

    def report_contacts(self, shape: Handle, report: bool = True) -> None:
        """Whether each step reports the shape's touching contacts (`reported_contacts`)."""
        self.shapes.write(shape, report=int(report))

    def set_wrench(
        self, body: Handle, torque=(0.0, 0.0, 0.0), force=(0.0, 0.0, 0.0)
    ) -> None:
        self.bodies.write(body, wrench=[*torque, *force], rest=0.0, asleep=0)

    def wake(self, body: Handle) -> None:
        """Wakes the body; its island wakes with it at the next substep."""
        self.bodies.write(body, rest=0.0, asleep=0)

    def wake_world(self, world: int) -> None:
        """Wakes every body of `world`. A shape attached or despawned there, or a body despawned, wakes it: the host
        does not know which islands the change touches."""
        self.bodies.write_world(world, rest=0.0, asleep=0)

    def compact(self) -> None:
        """Compacts both pools and points the moved bodies' shapes at their new rows."""
        remap = self.bodies.compact()
        rows = np.arange(remap.size)
        moved = set(remap[(remap >= 0) & (remap != rows)].tolist())
        if moved:
            for shape in self.shapes.handles():
                body = self._shape_body[shape.slot]
                if body is not None and self.bodies.row(body) in moved:
                    self.shapes.write(shape, body=self.bodies.row(body))
            self._link_rows = None
            self._solid_table = None
        self.shapes.compact()
        self._static_tree = None

    # ---- collision ---------------------------------------------------------------------------------------------------

    def dynamic_shape_counts(self) -> np.ndarray:
        """Per world, its live shapes on bodies."""
        handles = self.shapes.handles()
        worlds = [
            self.shapes.world(shape)
            for shape in handles
            if self._shape_body[shape.slot] is not None
        ]
        return np.bincount(
            np.asarray(worlds, dtype=np.int64), minlength=self.worlds
        )

    def static_shapes(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """The live static shapes' rows, worlds and boxes (low, high), meshes aside."""
        handles = [
            shape
            for shape in self.shapes.handles()
            if self._shape_body[shape.slot] is None
        ]
        rows = np.array(
            [self.shapes.row(shape) for shape in handles], dtype=np.int64
        )
        worlds = np.array(
            [self.shapes.world(shape) for shape in handles], dtype=np.int64
        )
        kinds = self.shapes.storages["kind"].to_numpy()[rows]
        geometry = (
            self.shapes.storages["geometry"].to_numpy()[rows].astype(np.float64)
        )
        solid = kinds != ShapeKind.MESH
        return (
            rows[solid],
            worlds[solid],
            static_boxes(kinds[solid], geometry[solid]).reshape(-1, 6),
        )

    def surface_triangles(
        self,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """The live meshes' triangles with an area, in mesh row order: their shape geometry (`surfaces.py`), active
        edge bits, mesh rows, worlds and boxes."""
        meshes = sorted(
            (self.shapes.row(shape), shape)
            for shape in self.shapes.handles()
            if shape.slot in self._surfaces
        )
        parts = []
        for row, shape in meshes:
            corners, active = self._surfaces[shape.slot]
            geometry, kept = triangle_rows(corners)
            parts.append(
                (
                    geometry,
                    active[kept],
                    np.full(kept.size, row),
                    np.full(kept.size, self.shapes.world(shape)),
                    triangle_boxes(corners[kept]).reshape(-1, 6),
                )
            )
        if not parts:
            empty = np.zeros(0, dtype=np.int64)
            return np.zeros((0, 10)), empty, empty, empty, np.zeros((0, 6))
        return tuple(
            np.concatenate(column) for column in zip(*parts, strict=True)
        )

    def static_owner(self, leaf: int) -> int:
        """The shape row a pair's static second names: the mesh row of a triangle leaf, else the row itself."""
        return (
            int(self._owners[triangle_leaf(leaf)]) if leaf < -1 else int(leaf)
        )

    def static_tree(self) -> StaticTree:
        """The static leaves' tree, built on the host when they last changed, with the surface table."""
        if self._static_tree is None:
            rows, worlds, boxes = self.static_shapes()
            geometry, edges, owners, triangle_worlds, triangle_bounds = (
                self.surface_triangles()
            )
            triangles = triangle_leaf(np.arange(owners.size, dtype=np.int64))
            rows = np.concatenate([rows, triangles])
            worlds = np.concatenate([worlds, triangle_worlds])
            boxes = np.concatenate([boxes, triangle_bounds])
            bounds, links, roots = build_static_tree(
                boxes, rows, worlds, self.worlds
            )
            if self.dtype != np.float64:
                # Round outward, so that a box in the narrower type still holds its shape.
                low = bounds[:, 0:3].astype(self.dtype)
                high = bounds[:, 3:6].astype(self.dtype)
                low = np.where(
                    low > bounds[:, 0:3],
                    np.nextafter(low, self.dtype(-np.inf)),
                    low,
                )
                high = np.where(
                    high < bounds[:, 3:6],
                    np.nextafter(high, self.dtype(np.inf)),
                    high,
                )
                bounds = np.concatenate([low, high], axis=1)
            # A storage has at least one row, so an empty table holds one unused triangle.
            count = max(owners.size, 1)
            table = np.zeros((count, 10))
            table[: owners.size] = geometry
            self._owners = owners
            self._static_tree = StaticTree(
                bounds=vd.storage.from_numpy(
                    np.ascontiguousarray(bounds, dtype=self.dtype)
                ),
                links=vd.storage.from_numpy(links),
                roots=vd.storage.from_numpy(roots),
                owners=vd.storage.from_numpy(
                    np.resize(owners, count).astype(np.int32)
                ),
            )
            self._surface_table = SurfaceTriangles(
                geometry=vd.storage.from_numpy(
                    np.ascontiguousarray(table, dtype=self.dtype)
                ),
                edges=vd.storage.from_numpy(
                    np.resize(edges, count).astype(np.int32)
                ),
            )
        return self._static_tree

    def surface_table(self) -> SurfaceTriangles:
        self.static_tree()
        return self._surface_table

    def hull_table(self) -> HullTable:
        """The added hulls, uploaded when one was last added."""
        if self._hull_table is None:
            hulls = self._hulls
            points = np.zeros((1, 3))
            facets = np.full((1, FACE), -1, dtype=np.int32)
            counts = np.zeros(1, dtype=np.int32)
            normals = np.zeros((1, 3))
            ranges = np.zeros((max(len(hulls), 1), 4), dtype=np.int32)
            if hulls:
                point_counts = np.array(
                    [hull.points.shape[0] for hull in hulls]
                )
                facet_counts = np.array([hull.counts.size for hull in hulls])
                point_starts = np.cumsum(point_counts) - point_counts
                ranges = np.stack(
                    [
                        point_starts,
                        point_counts,
                        np.cumsum(facet_counts) - facet_counts,
                        facet_counts,
                    ],
                    axis=1,
                ).astype(np.int32)
                points = np.concatenate([hull.points for hull in hulls])
                facets = np.concatenate(
                    [
                        np.where(hull.facets >= 0, hull.facets + start, -1)
                        for hull, start in zip(hulls, point_starts, strict=True)
                    ]
                ).astype(np.int32)
                counts = np.concatenate([hull.counts for hull in hulls]).astype(
                    np.int32
                )
                normals = np.concatenate([hull.normals for hull in hulls])
            self._hull_table = HullTable(
                ranges=vd.storage.from_numpy(ranges),
                points=vd.storage.from_numpy(
                    np.ascontiguousarray(points, dtype=self.dtype)
                ),
                facets=vd.storage.from_numpy(facets),
                counts=vd.storage.from_numpy(counts),
                normals=vd.storage.from_numpy(
                    np.ascontiguousarray(normals, dtype=self.dtype)
                ),
            )
        return self._hull_table

    def sdf_table(self) -> SdfTable:
        """The added fields, uploaded when one was last added."""
        if self._sdf_table is None:
            arrays = pack_sdfs(self._sdfs)
            real = {
                name: np.ascontiguousarray(arrays[name], dtype=self.dtype)
                for name in ("frames", "samples", "points", "chunks")
            }
            self._sdf_table = SdfTable(
                frames=vd.storage.from_numpy(real["frames"]),
                ranges=vd.storage.from_numpy(arrays["ranges"]),
                samples=vd.storage.from_numpy(real["samples"]),
                index=vd.storage.from_numpy(arrays["index"]),
                points=vd.storage.from_numpy(real["points"]),
                chunks=vd.storage.from_numpy(real["chunks"]),
            )
        return self._sdf_table

    def _pair_buffer(self, capacity: int) -> PairBuffer:
        return PairBuffer(
            pairs=vd.storage.zeros(
                dtype=vd.i32, shape=(max(int(capacity), 1), 2)
            ),
            counts=vd.storage.zeros(dtype=vd.u32, shape=(2,)),
        )

    @property
    def pair_capacity(self) -> int:
        return self.pairs.pairs.shape[0]

    def grow_pairs(self) -> bool:
        """After a step, doubles the pair buffer past the pairs the step found if they overflowed it (a readback)."""
        found = int(self.pairs.counts.to_numpy()[1])
        if found <= self.pair_capacity:
            return False
        capacity = self.pair_capacity
        while capacity < found:
            capacity *= 2
        self.pairs = self._pair_buffer(capacity)
        self.contacts = self._contact_buffer(capacity, self.sdf_pair_capacity)
        self.cones = None
        return True

    @property
    def sdf_pair_capacity(self) -> int:
        """The SDF pairs the contact buffer holds; 0 until an SDF shape is attached."""
        return (
            self.contacts.slots.shape[0] - self.pair_capacity * MANIFOLD_POINTS
        ) // SDF_SLOTS

    def grow_sdf_pairs(self) -> bool:
        """After a step, doubles the contact buffer's SDF pairs past the SDF pairs the step found if they overflowed
        it (a readback)."""
        found = int(self.contacts.found.to_numpy()[0])
        if found <= self.sdf_pair_capacity:
            return False
        capacity = max(self.sdf_pair_capacity, 1)
        while capacity < found:
            capacity *= 2
        self.contacts = self._contact_buffer(self.pair_capacity, capacity)
        self.cones = None
        return True

    def broadphase(self, hierarchy: bool | None = None) -> BroadPhase:
        """A `BroadPhase` for the pools' current capacities; by default with an LBVH when a world needs one."""
        if hierarchy is None:
            hierarchy = bool(
                np.any(self.dynamic_shape_counts() > ALL_PAIRS_LIMIT)
            )
        return BroadPhase(
            self.real,
            self.shapes.capacity,
            self.pair_capacity,
            self.worlds,
            hierarchy=hierarchy,
        )

    def shape_rows(self) -> ShapeRows:
        storages = self.shapes.storages
        return ShapeRows(
            body=storages["body"],
            kind=storages["kind"],
            material=storages["material"],
            filter=storages["filter"],
            geometry=storages["geometry"],
            hull=storages["hull"],
            sdf=storages["sdf"],
            world=storages["world"],
            active=storages["active"],
            report=storages["report"],
        )

    def broadphase_arguments(self) -> tuple:
        """`BroadPhase`'s arguments; take them again after a spawn, a compaction or a pair buffer growth."""
        if self.bounds is None or self.bounds.shape[0] != self.shapes.capacity:
            self.bounds = vd.storage.zeros(
                dtype=self.real, shape=(self.shapes.capacity, 6)
            )
        return (
            self.shape_rows(),
            self.bodies.storages["q"],
            self.bodies.storages["v"],
            self.bodies.storages["link"],
            self.settings,
            self.static_tree(),
            self.bounds,
            self.pairs.pairs,
            self.pairs.counts,
            np.uint32(self.shapes.rows),
        )

    def query_arguments(self, queries, hits) -> tuple:
        """`queries.SceneQueries`' arguments for the batch `queries` (`queries.query_rows`) into `hits`; take them
        again after a spawn or a compaction."""
        from .queries import LANES

        count = int(queries.world.shape[0])
        return (
            self.shape_rows(),
            self.surface_table(),
            self.hull_table(),
            self.sdf_table(),
            self.static_tree(),
            self.state(),
            self.model(),
            self.settings,
            queries,
            hits,
            np.uint32(self.shapes.rows),
            np.uint32(count),
            np.uint32(max(-(-count // LANES), 1)),
        )

    def candidate_pairs(self) -> np.ndarray:
        """The pairs the last broadphase wrote, as shape rows (a readback)."""
        written = int(self.pairs.counts.to_numpy()[0])
        return self.pairs.pairs.to_numpy()[:written]

    def _contact_buffer(
        self, capacity: int, sdf_capacity: int = 0
    ) -> ContactBuffer:
        slots = slot_count(capacity, sdf_capacity)
        return ContactBuffer(
            counts=vd.storage.zeros(dtype=vd.i32, shape=(capacity,)),
            slots=vd.storage.from_numpy(np.full(slots, -1, dtype=np.int32)),
            points=vd.storage.zeros(
                dtype=self.real, shape=(slots, POINT_FIELDS)
            ),
            found=vd.storage.zeros(dtype=vd.u32, shape=(1,)),
        )

    def narrowphase(self) -> NarrowPhase:
        return NarrowPhase(
            self.real, self.pair_capacity, self.sdf_pair_capacity
        )

    def narrowphase_arguments(self) -> tuple:
        """`NarrowPhase`'s arguments, over the pairs the last broadphase wrote; take them again after a pair buffer
        growth."""
        return (
            self.shape_rows(),
            self.surface_table(),
            self.hull_table(),
            self.sdf_table(),
            self.static_tree(),
            self.materials,
            self.bodies.storages["q"],
            self.bodies.storages["v"],
            self.settings,
            self.pairs.pairs,
            self.pairs.counts,
            self.contacts.counts,
            self.contacts.slots,
            self.contacts.points,
            self.contacts.found,
        )

    def live_slots(self) -> int:
        """The contact slots the last narrowphase filled, a prefix of the buffer (`ContactBuffer`); past it a slot
        may keep an earlier step's contents (a readback)."""
        sdf_pairs = 0
        if self.sdf_pair_capacity > 0:
            sdf_pairs = min(
                int(self.contacts.found.to_numpy()[0]), self.sdf_pair_capacity
            )
        return (
            len(self.candidate_pairs()) * MANIFOLD_POINTS
            + sdf_pairs * SDF_SLOTS
        )

    def contact_points(self) -> list[tuple[int, int, np.ndarray]]:
        """Per candidate pair with points, (shape row A, B's leaf, its point records in slot order) (a readback). B's
        leaf is a shape row or a mesh triangle's `triangle_leaf`; `static_owner` names its shape."""
        pairs = self.candidate_pairs()
        slots = self.live_slots()
        owners = self.contacts.slots.to_numpy()[:slots]
        points = self.contacts.points.to_numpy().astype(np.float64)[:slots]
        live = (owners >= 0) & (owners < len(pairs))
        return [
            (
                int(pairs[pair][0]),
                int(pairs[pair][1]),
                points[live & (owners == pair)],
            )
            for pair in np.unique(owners[live])
        ]

    def contact_manifolds(
        self,
    ) -> list[tuple[int, int, np.ndarray, np.ndarray]]:
        """`contact_points` as (shape row A, B's leaf, the first point's normal, points) where each point row is
        witness on A, witness on B, distance; a manifold's points share its normal."""
        return [
            (
                a,
                b,
                records[0, POINT_NORMAL : POINT_NORMAL + 3],
                records[:, :POINT_NORMAL],
            )
            for a, b, records in self.contact_points()
        ]

    # ---- stepping ----------------------------------------------------------------------------------------------------

    def write_settings(self, dt: float, substeps: int) -> None:
        options = self.solver
        values = np.zeros(SETTINGS, dtype=self.dtype)
        values[SET_STEP] = dt / substeps
        values[SET_RELATIVE_TOLERANCE] = options.relative_tolerance
        values[SET_ABSOLUTE_TOLERANCE] = options.absolute_tolerance
        values[SET_NEWTON_ITERATIONS] = options.newton_iterations
        values[SET_SEARCH_ITERATIONS] = options.search_iterations
        values[SET_SEARCH_TOLERANCE] = options.search_tolerance
        values[SET_FRAME_STEP] = dt
        values[SET_SLEEP_TIME] = self.sleep.time
        values[SET_SLEEP_SPEED] = self.sleep.speed
        values[SET_SLEEP_SPIN] = self.sleep.spin
        self.settings.copy_from_numpy(values)

    def state(self) -> BodyState:
        storages = self.bodies.storages
        return BodyState(
            q=storages["q"],
            v=storages["v"],
            rest=storages["rest"],
            asleep=storages["asleep"],
        )

    def asleep(self) -> np.ndarray:
        """Per body row, whether it sleeps (a readback)."""
        return self.bodies.storages["asleep"].to_numpy() != 0

    def model(self) -> BodyModel:
        storages = self.bodies.storages
        return BodyModel(
            inertia=storages["inertia"],
            wrench=storages["wrench"],
            world=storages["world"],
            active=storages["active"],
            link=storages["link"],
        )

    def arguments(self) -> tuple:
        """`FreeMotion`'s arguments. The pools' storages are reallocated when they grow, so take these again after a
        spawn."""
        rows = self.bodies.rows
        return (
            self.state(),
            self.model(),
            self.bodies.storages["free"],
            self.gravity,
            self.settings,
            np.uint32(rows),
            np.uint32(max(-(-rows // BODY_LANES), 1)),
        )

    def step_arguments(self) -> tuple:
        """`islands.ContactStep`'s arguments; take them again after a spawn, a compaction, a pair buffer growth or
        a material added."""
        from .islands import FRAME_FIELDS, STATS, ContactRows
        from .sensing import REPORT_FIELDS, ContactReport

        slots = self.contacts.slots.shape[0]
        cone = self.cone_size
        if self.cones is None:
            self.cones = ContactRows(
                bodies=vd.storage.zeros(dtype=vd.i32, shape=(slots, 2)),
                sizes=vd.storage.zeros(dtype=vd.i32, shape=(slots,)),
                bounds=vd.storage.zeros(dtype=self.real, shape=(slots,)),
                frames=vd.storage.zeros(
                    dtype=self.real, shape=(slots, FRAME_FIELDS)
                ),
                fields=vd.storage.zeros(
                    dtype=self.real, shape=(slots, cone, 2)
                ),
            )
            self.impulses = vd.storage.zeros(
                dtype=self.real, shape=(slots, cone)
            )
            self.report = ContactReport(
                count=vd.storage.zeros(dtype=vd.u32, shape=(1,)),
                shapes=vd.storage.zeros(dtype=vd.i32, shape=(slots, 2)),
                values=vd.storage.zeros(
                    dtype=self.real, shape=(slots, REPORT_FIELDS)
                ),
            )
            self.link_cones = None
        if self.contact_stats is None:
            self.contact_stats = vd.storage.zeros(dtype=vd.i32, shape=(STATS,))
        trees = self._tree_rows()
        if self.link_cones is None:
            self.link_cones = vd.storage.zeros(
                dtype=self.real, shape=(slots, 2, cone, 6)
            )
        broadphase = self.broadphase_arguments()
        rows = self.bodies.rows
        solids, tets = self.solid_elements()
        return (
            self.shape_rows(),
            self.surface_table(),
            self.hull_table(),
            self.sdf_table(),
            self.static_tree(),
            self.state(),
            self.model(),
            self.bodies.storages["free"],
            self.gravity,
            self.materials,
            self.settings,
            self.pairs.pairs,
            self.pairs.counts,
            self.contacts.counts,
            self.contacts.slots,
            self.contacts.points,
            self.contacts.found,
            self.cones,
            self.impulses,
            self.contact_stats,
            trees.topology,
            trees.parameters,
            trees.state,
            trees.control,
            trees.dynamics,
            trees.rows,
            self.link_rows(),
            self.link_cones,
            trees.sensor_layout,
            trees.sensors,
            self.report,
            np.uint32(rows),
            broadphase[-1],
            np.uint32(max(-(-rows // BODY_LANES), 1)),
            solids,
            np.uint32(max(-(-tets // BODY_LANES), 1)),
        )

    def contact_impulses(self) -> np.ndarray:
        """Per cone slot its impulse rows from the last substep, zero past the live slots (a readback);
        `contacts.slots` names a slot's pair."""
        impulses = self.impulses.to_numpy().astype(np.float64)
        impulses[self.live_slots() :] = 0.0
        return impulses

    def reported_contacts(self) -> tuple[np.ndarray, np.ndarray]:
        """The last step's touching points of the reporting shapes (a readback): per point its shape row A and B's
        leaf, and its position, the normal pushing A away from B and the force on A (`sensing.ContactReport`)."""
        count = int(self.report.count.to_numpy()[0])
        count = min(count, self.report.shapes.shape[0])
        return (
            self.report.shapes.to_numpy()[:count],
            self.report.values.to_numpy()[:count].astype(np.float64),
        )

    # ---- checks ------------------------------------------------------------------------------------------------------

    def validate(self, device: bool = False) -> None:
        """The pools' invariants, and that every live shape's body column names its body's current row in its
        world; with `device`, read back from the device."""
        self.bodies.validate(device)
        self.shapes.validate(device)
        live = self.shapes.handles()
        if {shape.slot for shape in live} != set(self._shape_body):
            raise AssertionError(
                "the shapes' body table differs from the live shapes"
            )
        kinds = self.shapes.storages["kind"].to_numpy()
        meshes = {
            shape.slot
            for shape in live
            if kinds[self.shapes.row(shape)] == ShapeKind.MESH
        }
        if meshes != set(self._surfaces):
            raise AssertionError(
                "the surface table differs from the live meshes"
            )
        hull_numbers = self.shapes.storages["hull"].to_numpy()
        sdf_numbers = self.shapes.storages["sdf"].to_numpy()
        for shape in live:
            row = self.shapes.row(shape)
            if (kinds[row] == ShapeKind.HULL) != (
                0 <= hull_numbers[row] < len(self._hulls)
            ):
                raise AssertionError(
                    f"shape {shape} names a hull and is not one, or is one and names none"
                )
            if (kinds[row] == ShapeKind.SDF) != (
                0 <= sdf_numbers[row] < len(self._sdfs)
            ):
                raise AssertionError(
                    f"shape {shape} names a field and is not one, or is one and names none"
                )
        if (
            any(
                kinds[self.shapes.row(shape)] == ShapeKind.SDF for shape in live
            )
            and self.sdf_pair_capacity == 0
        ):
            raise AssertionError(
                "an SDF shape is live and the contact buffer has no room for SDF pairs"
            )
        body_rows = self.shapes.storages["body"].to_numpy() if device else None
        for shape in live:
            body = self._shape_body[shape.slot]
            if body is None:
                continue
            if self.bodies.world(body) != self.shapes.world(shape):
                raise AssertionError(
                    f"shape {shape} is not in its body's world"
                )
            if body_rows is not None and body_rows[
                self.shapes.row(shape)
            ] != self.bodies.row(body):
                raise AssertionError(
                    f"shape {shape} does not name its body's row"
                )
        live_bodies = set(self.bodies.handles())
        for solid in self._solids:
            if not live_bodies.issuperset(solid.particles):
                raise AssertionError("a promoted solid lost a particle")
        if device and self._solid_table is not None:
            indices = self._solid_table.indices.to_numpy()
            corners = indices[indices[1] :].reshape(-1, 4)
            expected = [
                np.array(
                    [self.bodies.row(particle) for particle in solid.particles]
                )[solid.tets]
                for solid in self._solids
            ]
            if (
                self._solid_capacity == self.bodies.capacity
                and not np.array_equal(
                    corners, np.concatenate(expected) if expected else corners
                )
            ):
                raise AssertionError(
                    "the solid table does not name its tets' particle rows"
                )
        templates = (
            {} if self.articulations is None else self.articulations.templates
        )
        if self.articulations is not None:
            self.articulations.validate(device)
        if set(self._links) != set(templates):
            raise AssertionError(
                "the proxies' table differs from the live articulation rows"
            )
        for row, handles in self._links.items():
            if len(handles) != templates[row].link_count:
                raise AssertionError(
                    f"articulation row {row} has a proxy per link"
                )
            if len({self.bodies.world(handle) for handle in handles}) != 1:
                raise AssertionError(
                    f"articulation row {row}'s proxies are in more than one world"
                )
        if device:
            link = self.bodies.storages["link"].to_numpy()
            proxies = {
                self.bodies.row(handle): (row, index)
                for row, handles in self._links.items()
                for index, handle in enumerate(handles)
            }
            for body in self.bodies.handles():
                row = self.bodies.row(body)
                named = tuple(link[row])
                if row not in proxies and named == (PARTICLE, -1):
                    continue
                if named != proxies.get(row, (-1, -1)):
                    raise AssertionError(
                        f"body {body}'s link column does not name its link"
                    )
            if self._link_rows is not None and proxies:
                table = self._link_rows.to_numpy()
                for body_row, (row, index) in proxies.items():
                    if table[row, index] != body_row:
                        raise AssertionError(
                            f"the link rows table misses link {index} of articulation row {row}"
                        )

    def _check_world(self, world: int) -> None:
        if not 0 <= world < self.worlds:
            raise ValueError(
                f"world {world} is outside the scene's {self.worlds} worlds"
            )


class FreeMotion(vd.Module):
    """`substeps` substeps of the free bodies with no constraints between them."""

    def __init__(self, real, substeps: int) -> None:
        super().__init__()
        self.real = real
        self.substeps = int(substeps)

    def forward(
        self,
        state: BodyState,
        model: BodyModel,
        free: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
        gravity: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
        settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
        count: vd.u32,
        groups: vd.u32,
    ) -> None:
        for _ in range(self.substeps):
            predict_bodies(
                state,
                model,
                free,
                gravity,
                settings,
                count,
                grid=(groups, 1, 1),
                specializations={REAL: self.real},
            )
            integrate_bodies(
                state,
                model,
                free,
                settings,
                count,
                grid=(groups, 1, 1),
                specializations={REAL: self.real},
            )

"""Staggered coupling of deformables with the pools' rigid bodies and articulations (architecture.md 7.4,
`PoolCoupling`). The deformables are either family, mesh deformables
(`MeshDeformables`, VBD) or continuum material (`Continuum`, MLS-MPM, or `MixedContinuum`, implicit Mixed MPM for
granular material); all take colliders and return their impulses the same way.

A step moves the rigid side first; then the deformables, each coupled shape a collider moving from its pose at the
step's start toward its pose at the step's end. Every coupled body responds to its colliders' reactions within the
deformables' step, substep by substep. A free body takes the pose and the change of velocity it ends with. Every
family's solve takes each articulation's change of generalized velocity as unknowns, on the inertia and motion
columns the rigid step factored (`kernels.Dynamics`), so its joints share the reactions exactly and its
velocities take the change. A body whose response came a step late would gain energy on a deformable stiff
against its mass: a link holding to its motion pressed sand under a foot without bound. Everything runs on the device; the host only refreshes the pools' row tables when the pools compact.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Annotated, Sequence, Union

import numpy as np
import vernon_dsl as vd

from .bodies import Scene
from .continuum_cook import CookedContinuum
from .deformable_contact import (
    BODY_CENTER,
    BODY_FIELDS,
    ColliderCapacity,
    ColliderMesh,
    box_collider,
    convex_collider,
    sphere_collider,
)
from .deformable_coupling import (
    COUPLING_LANES,
    COUPLING_SETTINGS,
    EXTENT_FIELDS,
    START_FIELDS,
    CouplingRows,
    RigidRows,
    capture_starts,
    load_bodies,
    respond_bodies,
    rest_colliders,
    shape_motion,
)
from .deformable_pool import (
    DeformableBlock,
    DeformablePool,
    DeformableSpawn,
    fitting_tier,
)
from .ground import FLAT_GROUND, Plane
from .islands import ContactStep
from .kernels import (
    BALL,
    CONFIGS,
    DOF_CAP,
    FREE,
    LINKS,
    PRISMATIC,
    REVOLUTE,
    TRIANGLE,
    WORLDS,
    Dynamics,
    SensorLayout,
    Topology,
    dof_paths,
    moves,
    row_sizes,
    sense,
)
from .kernels import State as TreeState
from .mixed_step import MixedContinuumOptions, MixedContinuumWorld
from .mpm import ContinuumOptions, ContinuumWorld
from .pools import Handle
from .spatial import DOFS, REAL, quaternion_product
from .template import GRAVITY, MAT_FRICTION, ShapeKind
from .tree_rows import numpy_dtype, sensor_storages
from .vbd import VbdOptions

# Segments around a cylinder's and points over a capsule's collider hull.
ROUND_SEGMENTS = 32
ROUND_POINTS = 200
# The rigid step's specializations `take_articulations` and `load_articulations` read; a kernel takes only those it
# reaches.
TAKE_SPECIALIZATIONS = (REAL, LINKS, DOFS, CONFIGS)
LOAD_SPECIALIZATIONS = (REAL, LINKS, DOFS, TRIANGLE, WORLDS, DOF_CAP)


def tree_specializations(cooked: dict, keys: tuple) -> dict:
    return {key: cooked[key] for key in keys}


def _rounded_points(radius: float, half: float, cylinder: bool) -> np.ndarray:
    if cylinder:
        angle = 2.0 * np.pi * np.arange(ROUND_SEGMENTS) / ROUND_SEGMENTS
        ring = np.stack(
            [
                radius * np.cos(angle),
                radius * np.sin(angle),
                np.zeros(ROUND_SEGMENTS),
            ],
            axis=1,
        )
        return np.concatenate(
            [ring + [0.0, 0.0, half], ring - [0.0, 0.0, half]]
        )
    points = sphere_collider(radius, ROUND_POINTS).vertices
    return points + np.where(points[:, 2:3] >= 0.0, half, -half) * np.array(
        [0.0, 0.0, 1.0]
    )


def _collider(
    kind: ShapeKind, size: np.ndarray, hull_points=None
) -> ColliderMesh:
    if kind == ShapeKind.BOX:
        return box_collider(size)
    if kind == ShapeKind.SPHERE:
        return sphere_collider(size[0], ROUND_POINTS)
    if kind in (ShapeKind.CAPSULE, ShapeKind.CYLINDER):
        return convex_collider(
            _rounded_points(size[0], size[1], kind == ShapeKind.CYLINDER)
        )
    if kind == ShapeKind.HULL and hull_points is not None:
        return convex_collider(hull_points)
    raise ValueError(
        f"a {kind.name} shape does not couple; the ground is the deformables' own (their options' ground)"
    )


@dataclass(frozen=True)
class MeshDeformables:
    """Mesh deformables on VBD, spawned into one world of a pool fitted to them and their colliders
    (`deformable_pool.DeformablePool`), under `gravity` and on `ground` (None for none). Their friction is the
    options' against every collider; their holds name colliders by their index among the coupled shapes, posed
    where the shapes are when the coupling is made. Each articulation's change of velocity is one block of
    unknowns in the sweeps (`vbd.solve_systems`), as each free body's is."""

    spawns: Sequence[DeformableSpawn]
    options: VbdOptions = VbdOptions()
    gravity: tuple[float, float, float] = (0.0, 0.0, -GRAVITY)
    ground: Plane | None = FLAT_GROUND

    def world(
        self, real, colliders, friction, bodies, articulations, dofs
    ) -> DeformablePool:
        capacity = ColliderCapacity.fitting(
            colliders, bodies, dofs=dofs if articulations else 0
        )
        pool = DeformablePool(
            fitting_tier(self.spawns, colliders=capacity),
            real,
            replace(self.options, reactions=True),
        )
        pool.set_world(0, self.gravity, self.ground)
        pool.set_colliders(0, colliders, bodies, articulations)
        return pool

    def spawn(self, pool: DeformablePool) -> tuple[DeformableBlock, ...]:
        return tuple(pool.spawn(0, s) for s in self.spawns)


@dataclass(frozen=True)
class Continuum:
    """Cooked continuum material on MLS-MPM (`mpm.ContinuumWorld`) of at most `blocks` active grid blocks. Its
    friction against a collider is the coupled shape's material's; its contact solve takes each articulation's
    change of velocity as unknowns."""

    cooked: CookedContinuum
    options: ContinuumOptions = ContinuumOptions()
    blocks: int | None = None

    def world(
        self, real, colliders, friction, bodies, articulations, dofs
    ) -> ContinuumWorld:
        return ContinuumWorld(
            self.cooked,
            real,
            self.options,
            colliders,
            friction,
            bodies,
            articulations,
            dofs,
            blocks=self.blocks,
        )


@dataclass(frozen=True)
class MixedContinuum:
    """Cooked granular material on implicit Mixed MPM (`mixed_step.MixedContinuumWorld`) of at most `blocks` grid
    blocks, one implicit step per coupling step. Its friction against a collider is the coupled shape's material's;
    its solve takes each articulation's change of velocity as unknowns."""

    cooked: CookedContinuum
    options: MixedContinuumOptions = MixedContinuumOptions()
    blocks: int | None = None

    def world(
        self, real, colliders, friction, bodies, articulations, dofs
    ) -> MixedContinuumWorld:
        return MixedContinuumWorld(
            self.cooked,
            real,
            self.options,
            colliders,
            friction,
            bodies,
            articulations,
            dofs,
            blocks=self.blocks,
        )


Deformables = Union[MeshDeformables, Continuum, MixedContinuum]


def shape_collider(scene: Scene, shape: Handle) -> ColliderMesh:
    """The collider mesh of a pools shape in the shape's frame: a box, a sphere's, a capsule's or a cylinder's
    hull, or a hull shape's points' hull."""
    row = scene.shapes.row(shape)
    kind = ShapeKind(int(scene.shapes.storages["kind"].to_numpy()[row]))
    size = (
        scene.shapes.storages["geometry"]
        .to_numpy()[row, 0:3]
        .astype(np.float64)
    )
    hull = None
    if kind == ShapeKind.HULL:
        hull = scene.hull(
            int(scene.shapes.storages["hull"].to_numpy()[row])
        ).points
    return _collider(kind, size, hull)


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def load_articulations(
    topology: Topology,
    dynamics: Dynamics,
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    frame_links: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    rows: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    dofs: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    mass: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write],
    inverse: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write],
    jacobian: vd.TensorView[REAL, (vd.dyn, 6, vd.dyn), vd.read_write],
    systems: vd.u32,
    row_start: vd.u32,
    row_count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each articulation system's tables (`continuum_contact.SystemSolve`) for its row among this launch's
    `row_count` from `row_start`: its dofs, its inertia `A` and `L^-1` as the rigid step's last substep factored
    them, and per frame the Jacobian to its spin and the push of its center from the dofs' motion columns, which
    are about the tree root's origin."""
    y = gid[0]
    if y < systems:
        w = rows[y]
        if w >= vd.i32(row_start) and w < vd.i32(row_start + row_count):
            unused_links, n, unused_configs, unused_loops = row_sizes(
                topology, w
            )
            dofs[y] = n
            for e in range(n * (n + 1) // 2):
                vd.scatter(mass, (y, e), dynamics.mass[w, e])
                vd.scatter(inverse, (y, e), dynamics.inverse[w, e])
            dof_link, dof_end = dof_paths(topology, w, n)
            for m in range(offsets[y], offsets[y + 1]):
                f = members[m]
                link = frame_links[f]
                root = topology.joints[w, link][4]
                row = bodies[f]
                arm = row[BODY_CENTER : BODY_CENTER + 3] - vd.Vector(
                    [
                        dynamics.poses[w, root, 9],
                        dynamics.poses[w, root, 10],
                        dynamics.poses[w, root, 11],
                    ]
                )
                for e in vd.static(range(DOF_CAP)):
                    if e < n:
                        angular = arm * 0.0
                        linear = arm * 0.0
                        if moves(dof_link, dof_end, e, link):
                            angular = vd.Vector(
                                [
                                    dynamics.columns[w, e, 0],
                                    dynamics.columns[w, e, 1],
                                    dynamics.columns[w, e, 2],
                                ]
                            )
                            linear = vd.Vector(
                                [
                                    dynamics.columns[w, e, 3],
                                    dynamics.columns[w, e, 4],
                                    dynamics.columns[w, e, 5],
                                ]
                            ) + vd.cross(angular, arm)
                        for k in vd.static(range(3)):
                            vd.scatter(jacobian, (f, k, e), angular[k])
                            vd.scatter(jacobian, (f, 3 + k, e), linear[k])


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def take_articulations(
    topology: Topology,
    state: TreeState,
    taken: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read],
    moved: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read],
    rows: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    systems: vd.u32,
    row_start: vd.u32,
    row_count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each articulation's row of this launch takes the change of velocity its system took over the deformables'
    step, and its configuration the displacement that moved its colliders, by the rigid step's integration, so the
    next step starts where the deformables left its colliders."""
    y = gid[0]
    if y < systems:
        w = rows[y]
        if w >= vd.i32(row_start) and w < vd.i32(row_start + row_count):
            links, dofs, unused_configs, unused_loops = row_sizes(topology, w)
            for e in range(dofs):
                vd.scatter(state.v, (w, e), state.v[w, e] + taken[y, e])
            for link in range(links):
                joint = topology.joints[w, link]
                kind = joint[1]
                d = joint[2]
                c = joint[3]
                if kind == REVOLUTE or kind == PRISMATIC:
                    vd.scatter(state.q, (w, c), state.q[w, c] + moved[y, d])
                elif kind == BALL or kind == FREE:
                    rotation = vd.Vector(
                        [
                            state.q[w, c],
                            state.q[w, c + 1],
                            state.q[w, c + 2],
                            state.q[w, c + 3],
                        ]
                    )
                    spin = vd.Vector(
                        [
                            REAL(0.0),
                            moved[y, d],
                            moved[y, d + 1],
                            moved[y, d + 2],
                        ]
                    )
                    turned = rotation + 0.5 * quaternion_product(spin, rotation)
                    turned = turned / vd.norm(turned)
                    for k in vd.static(range(4)):
                        vd.scatter(state.q, (w, c + k), turned[k])
                    if kind == FREE:
                        for k in vd.static(range(3)):
                            vd.scatter(
                                state.q,
                                (w, c + 4 + k),
                                state.q[w, c + 4 + k] + moved[y, d + 3 + k],
                            )


class PoolCoupling:
    """`deformables` in world `world` of `scene`, coupled with the scene's `shapes`, which are their colliders in
    order, by staggered exchange (module docstring). It owns the contact step of the scene's rigid side, the poses
    and velocities of the free bodies its shapes are on, and their links' trees' velocity changes; `solver` is the
    deformables' world."""

    def __init__(
        self,
        scene: Scene,
        shapes: Sequence[Handle],
        deformables: Deformables,
        *,
        world: int = 0,
        substeps: int = 1,
    ) -> None:
        if not shapes:
            raise ValueError("a coupling has at least one shape")
        if any(scene.shapes.world(shape) != world for shape in shapes):
            raise ValueError(f"every coupled shape is in world {world}")
        self.scene = scene
        self.shapes = tuple(shapes)
        self.substeps = int(substeps)
        meshes = [shape_collider(scene, shape) for shape in self.shapes]
        friction = [
            scene.shape_material(shape).friction for shape in self.shapes
        ]
        bodies = [scene.shape_body(shape) for shape in self.shapes]
        self._bodies = list(
            dict.fromkeys(body for body in bodies if body is not None)
        )
        members = [
            [c for c, body in enumerate(bodies) if body == group]
            for group in self._bodies
        ]
        trees = scene.articulations
        self.jointed = trees is not None
        links = self._frame_links()
        articulations = []
        if self.jointed:
            rows = dict.fromkeys(int(tree) for tree, _ in links if tree >= 0)
            articulations = [
                [f for f, (tree, _) in enumerate(links) if tree == row]
                for row in rows
            ]
        self._articulations = articulations
        dofs = trees.layout.sizes["dofs"] if trees is not None else 0
        self.solver = deformables.world(
            scene.real, meshes, friction, members, articulations, dofs
        )
        self._link_table = None
        self._tree_table = None
        self.rigid = ContactStep.for_scene(scene, self.substeps)
        self.starts = vd.storage.zeros(
            dtype=scene.real, shape=(len(self.shapes), START_FIELDS)
        )
        self._offsets = vd.storage.from_numpy(
            np.cumsum([0] + [len(m) for m in members]).astype(np.int32)
        )
        self._members = vd.storage.from_numpy(
            np.array(sum(members, []) or [0], dtype=np.int32)
        )
        self._shape_rows = np.full(len(self.shapes), -1, dtype=np.int32)
        self._group_rows = np.full(
            max(len(self._bodies), 1), -1, dtype=np.int32
        )
        self._shape_table = None
        self._group_table = None
        trees = scene.articulations
        real = scene.real
        rows, links = (
            (trees.layout.worlds, trees.layout.sizes["links"])
            if trees is not None
            else (1, 1)
        )
        # The articulations' link poses sensed before the rigid step; with no IMUs this sensing keeps no state.
        self._sensors = sensor_storages(rows, links, 1, 1, real)
        frames = np.zeros((rows, 1, 7))
        frames[:, :, 3] = 1.0
        self._sensor_layout = SensorLayout(
            counts=vd.storage.zeros(dtype=vd.i32, shape=(rows, 2)),
            imu_links=vd.storage.zeros(dtype=vd.i32, shape=(rows, 1)),
            imu_frames=vd.storage.from_numpy(frames.astype(numpy_dtype(real))),
            ray_links=vd.storage.zeros(dtype=vd.i32, shape=(rows,)),
            rays=vd.storage.zeros(dtype=real, shape=(rows, 1, 3)),
        )
        self.dt = 0.0
        self._shape_friction = vd.storage.from_numpy(
            scene.materials.to_numpy()[
                scene.shapes.storages["material"].to_numpy(), MAT_FRICTION
            ].astype(numpy_dtype(real))
        )
        # The interval's length, both as it opens and as it closes (`deformable_coupling.CPL_*`).
        self._timing = vd.storage.zeros(dtype=real, shape=(COUPLING_SETTINGS,))
        # The links' wrenches `respond_bodies` zeroes, since an articulation's system takes its links' impulses, and
        # the selection's rows, which a coupling of fixed shapes does without.
        self._wrench = vd.storage.zeros(
            dtype=real, shape=(max(len(self._bodies), 1), 6)
        )
        self._unselected = {
            name: vd.storage.zeros(dtype=vd.i32, shape=(1,))
            for name in ("pins", "holders", "counts", "members")
        }
        self._unbounded = vd.storage.zeros(dtype=real, shape=(1, EXTENT_FIELDS))
        # The mesh deformables' handles in `solver`, in their spawns' order.
        self.handles: tuple[DeformableBlock, ...] = ()
        if isinstance(deformables, MeshDeformables):
            # A hold to a collider keeps its place in the collider's frame where the spawn finds it.
            self._capture_starts()
            count = len(self.shapes)
            rest_colliders(
                self._rigid(self._sensors.link_poses),
                self._coupling(),
                self.solver.colliders,
                np.uint32(count),
                grid=(-(-count // COUPLING_LANES), 1, 1),
                specializations={REAL: real},
            )
            self.handles = deformables.spawn(self.solver)

    def _rigid(self, link_poses: vd.storage.TensorStorage) -> RigidRows:
        """The scene's rigid rows, its links posed by `link_poses`."""
        bodies = self.scene.bodies.storages
        shapes = self.scene.shapes.storages
        return RigidRows(
            q=bodies["q"],
            v=bodies["v"],
            rest=bodies["rest"],
            asleep=bodies["asleep"],
            inertia=bodies["inertia"],
            link=bodies["link"],
            link_poses=link_poses,
            shape_body=shapes["body"],
            shape_kind=shapes["kind"],
            geometry=shapes["geometry"],
            shape_friction=self._shape_friction,
        )

    def _coupling(self) -> CouplingRows:
        """The coupling's rows with a slot per coupled shape and a responding body per coupled body."""
        shape_rows, group_rows = self._row_tables()
        return CouplingRows(
            settings=self._timing,
            extents=self._unbounded,
            slot_shapes=shape_rows,
            starts=self.starts,
            body_rows=group_rows,
            wrench=self._wrench,
            **self._unselected,
        )

    def _capture_starts(self) -> None:
        self._sense_links()
        count = len(self.shapes)
        capture_starts(
            self._rigid(self._sensors.link_poses),
            self._coupling(),
            np.uint32(count),
            grid=(-(-count // COUPLING_LANES), 1, 1),
            specializations={REAL: self.scene.real},
        )

    def _sense_links(self) -> None:
        trees = self.scene.articulations
        if trees is None:
            return
        for start, count, cooked in self.rigid.launches:
            sense(
                trees.topology,
                trees.parameters,
                trees.state,
                self._sensor_layout,
                self._sensors,
                self.scene.settings,
                count,
                start,
                grid=(count, 1, 1),
                specializations=cooked,
            )

    def _frame_links(self) -> np.ndarray:
        """Per coupled body its (articulation row, link), -1 rows for a free body's."""
        table = self.scene.bodies.storages["link"].to_numpy()
        rows = [self.scene.bodies.row(body) for body in self._bodies]
        return np.array(
            [table[row] for row in rows] or np.zeros((0, 2)), dtype=np.int32
        ).reshape(-1, 2)

    def _row_tables(
        self,
    ) -> tuple[vd.storage.TensorStorage, vd.storage.TensorStorage]:
        shape_rows = np.array(
            [self.scene.shapes.row(shape) for shape in self.shapes],
            dtype=np.int32,
        )
        group_rows = np.array(
            [self.scene.bodies.row(body) for body in self._bodies] or [0],
            dtype=np.int32,
        )
        if self._shape_table is None or not np.array_equal(
            shape_rows, self._shape_rows
        ):
            self._shape_rows = shape_rows
            self._shape_table = vd.storage.from_numpy(shape_rows)
        if self._group_table is None or not np.array_equal(
            group_rows, self._group_rows
        ):
            self._group_rows = group_rows
            self._group_table = vd.storage.from_numpy(group_rows)
            if self.jointed:
                links = self._frame_links()
                self._link_table = vd.storage.from_numpy(
                    np.ascontiguousarray(links[:, 1])
                )
                trees = [
                    links[frames[0], 0] for frames in self._articulations
                ] or [0]
                self._tree_table = vd.storage.from_numpy(
                    np.array(trees, dtype=np.int32)
                )
        return self._shape_table, self._group_table

    def step(self, dt: float) -> None:
        scene = self.scene
        if dt != self.dt:
            scene.write_settings(dt, self.substeps)
            self._timing[0:COUPLING_SETTINGS] = np.full(
                COUPLING_SETTINGS, dt, numpy_dtype(scene.real)
            )
            self.dt = dt
        coupling = self._coupling()
        count = len(self.shapes)
        grid = (-(-count // COUPLING_LANES), 1, 1)
        specializations = {REAL: scene.real}
        self._capture_starts()
        self.rigid(*scene.step_arguments())
        trees = scene.articulations
        # The step senses its rows' links at its end.
        rigid = self._rigid(
            trees.sensors.link_poses
            if trees is not None
            else self._sensors.link_poses
        )
        shape_motion(
            rigid,
            coupling,
            self.solver.colliders,
            np.uint32(count),
            grid=grid,
            specializations=specializations,
        )
        groups = len(self._bodies)
        group_grid = (-(-groups // COUPLING_LANES), 1, 1)
        if groups:
            load_bodies(
                rigid,
                coupling,
                self._offsets,
                self._members,
                self.solver.bodies,
                np.int32(1),
                np.uint32(groups),
                grid=group_grid,
                specializations=specializations,
            )
        systems = np.uint32(len(self._articulations))
        system_grid = (
            max(-(-len(self._articulations) // COUPLING_LANES), 1),
            1,
            1,
        )
        if systems:
            trees = scene.articulations
            system = self.solver.system_solve
            for start, rows, cooked in self.rigid.launches:
                load_articulations(
                    trees.topology,
                    trees.dynamics,
                    self.solver.bodies,
                    self._link_table,
                    self._tree_table,
                    system.offsets,
                    system.members,
                    system.dofs,
                    system.mass,
                    system.inverse,
                    system.jacobian,
                    systems,
                    np.uint32(start),
                    np.uint32(rows),
                    grid=system_grid,
                    specializations=tree_specializations(
                        cooked, LOAD_SPECIALIZATIONS
                    ),
                )
        self.solver.step(dt)
        if systems:
            trees = scene.articulations
            system = self.solver.system_solve
            for start, rows, cooked in self.rigid.launches:
                take_articulations(
                    trees.topology,
                    trees.state,
                    system.taken,
                    system.moved,
                    self._tree_table,
                    systems,
                    np.uint32(start),
                    np.uint32(rows),
                    grid=system_grid,
                    specializations=tree_specializations(
                        cooked, TAKE_SPECIALIZATIONS
                    ),
                )
        if groups:
            respond_bodies(
                rigid,
                coupling,
                self.solver.colliders,
                self.solver.reactions,
                self.solver.bodies,
                self._offsets,
                self._members,
                np.int32(0),
                np.uint32(groups),
                grid=group_grid,
                specializations=specializations,
            )

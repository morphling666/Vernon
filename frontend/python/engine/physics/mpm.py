"""The continuum's step (architecture.md 7.3): MLS-MPM substeps on the sparse block grid with the convex contact
solve, against colliders that are rigid bodies' meshes.

A substep moves the colliders' frames over it, builds the grid from the points, gathers the nodes' free
velocities, solves them and the responding systems' changes of velocity against the contacts, and transfers the
nodes back to the points. The substep count is static: the fewest substeps within the step that keep
the fastest wave and the expected material speed within `cfl` of a grid spacing per substep.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

import numpy as np
import vernon_dsl as vd

from .continuum import (
    BLOCK_NODES,
    CONTINUUM_SETTINGS,
    GRID_LANES,
    NEIGHBORS,
    SET_ABSOLUTE_TOLERANCE,
    SET_GRAVITY,
    SET_GROUND,
    SET_GROUND_FRICTION,
    SET_MARGIN,
    SET_ORIGIN,
    SET_PLANE_NORMAL,
    SET_PLANE_OFFSET,
    SET_RELATIVE_TOLERANCE,
    SET_SEARCH_TOLERANCE,
    SET_SPACING,
    SET_STEP,
    STAT_BLOCKS,
    STAT_CONTACTS,
    STAT_ITERATIONS,
    STAT_LOST,
    STATS,
    TRANSFER_FIELDS,
    BuildGrid,
    ContinuumModel,
    ContinuumState,
    GridBlocks,
    GridNodes,
    gather_nodes,
    grid_to_points,
    node_volumes,
    point_flow,
    point_transfers,
)
from .continuum_contact import (
    CONTACT_SLOTS,
    NODE_PARTIALS,
    SHARE_FIELDS,
    SLOT_FIELDS,
    SOLVE_FIELDS,
    BodySolve,
    ColliderNormals,
    ContactSolve,
    ContactSolver,
    NodeSolve,
    PointContacts,
    SystemSolve,
    pseudo_normals,
)
from .continuum_cook import CookedContinuum
from .deformable_contact import (
    BODY_CENTER,
    BODY_FIELDS,
    BODY_INVERSE_INERTIA,
    BODY_INVERSE_MASS,
    BODY_LINEAR,
    CONTACT_LANES,
    REACTION_LANES,
    SPAN_FIELDS,
    ColliderCapacity,
    ColliderMesh,
    ColliderRows,
    advance_colliders,
    clear_reactions,
    collider_tables,
    free_systems,
    pose_row,
    span_colliders,
)
from .ground import FLAT_GROUND, Plane
from .spatial import REAL, device_real
from .template import GRAVITY

_NUMPY = {vd.f64: np.float64, vd.f32: np.float32}


@dataclass(frozen=True)
class ContinuumOptions:
    """The ground is a plane (None for none) of friction `ground_friction`; a collider's friction is given with it.
    A point within `margin` spacings of a surface is a contact. The substep keeps the fastest wave plus `speed`
    (m/s), the fastest the material is expected to move, within `cfl` of a spacing. The contact solve takes at most
    `newton_iterations` iterations, each a direction from `conjugate_iterations` preconditioned conjugate gradients
    iterations and `search_iterations` line search iterations along it, and stops at
    `relative_tolerance` of the momentum's scale, or `absolute_tolerance` (in sqrt(kg) m/s); `search_tolerance` ends
    a line search."""

    gravity: tuple[float, float, float] = (0.0, 0.0, -GRAVITY)
    ground: Plane | None = FLAT_GROUND
    ground_friction: float = 0.5
    margin: float = 0.5
    cfl: float = 0.5
    speed: float = 2.0
    newton_iterations: int = 16
    conjugate_iterations: int = 1
    search_iterations: int = 12
    relative_tolerance: float = 5.0e-2
    absolute_tolerance: float = 0.0
    search_tolerance: float = 1.0e-3


def substep_count(
    cooked: CookedContinuum, options: ContinuumOptions, dt: float
) -> int:
    longest = options.cfl * cooked.spacing / (cooked.wave_speed + options.speed)
    return max(1, math.ceil(dt / longest - 1e-9))


def occupied_blocks(cooked: CookedContinuum) -> int:
    """The active blocks the cooked points need where they start."""
    scaled = (cooked.positions - cooked.origin) / cooked.spacing
    base = np.floor(scaled - 0.5).astype(np.int64)
    blocks = np.unique(base // 4, axis=0)
    reached = (
        blocks[:, None, :]
        + np.array([[t & 1, (t >> 1) & 1, t >> 2] for t in range(NEIGHBORS)])
    ).reshape(-1, 3)
    return int(np.unique(reached, axis=0).shape[0])


def continuum_settings(
    options: ContinuumOptions, cooked: CookedContinuum, h: float
) -> np.ndarray:
    settings = np.zeros(CONTINUUM_SETTINGS)
    settings[SET_STEP] = h
    settings[SET_GRAVITY : SET_GRAVITY + 3] = options.gravity
    if options.ground is not None:
        settings[SET_GROUND] = 1.0
        settings[SET_PLANE_NORMAL : SET_PLANE_NORMAL + 3] = (
            options.ground.normal
        )
        settings[SET_PLANE_OFFSET] = options.ground.offset
    settings[SET_GROUND_FRICTION] = options.ground_friction
    settings[SET_SPACING] = cooked.spacing
    settings[SET_ORIGIN : SET_ORIGIN + 3] = cooked.origin
    settings[SET_MARGIN] = options.margin * cooked.spacing
    settings[SET_RELATIVE_TOLERANCE] = options.relative_tolerance
    settings[SET_ABSOLUTE_TOLERANCE] = options.absolute_tolerance
    settings[SET_SEARCH_TOLERANCE] = options.search_tolerance
    return settings


class ContinuumSubstep(vd.Module):
    """One substep of `points` points on at most `capacity` active blocks against `colliders` colliders, moving
    with `frames` frames of `systems` responding systems; `serial` sorts for the CPU."""

    def __init__(
        self,
        real,
        points: int,
        capacity: int,
        colliders: int,
        frames: int,
        systems: int,
        options: ContinuumOptions,
        serial: bool,
    ) -> None:
        super().__init__()
        self.real = real
        self.points = points
        self.capacity = capacity
        self.colliders = colliders
        self.point_grid = (-(-points // GRID_LANES), 1, 1)
        self.collider_grid = (max(-(-colliders // CONTACT_LANES), 1), 1, 1)
        self.specializations = {REAL: real}
        self.grid = BuildGrid(real, points, capacity, serial)
        self.contact = ContactSolver(
            real,
            points,
            capacity,
            colliders,
            frames,
            systems,
            options.newton_iterations,
            options.conjugate_iterations,
            options.search_iterations,
        )

    def forward(
        self,
        state: ContinuumState,
        model: ContinuumModel,
        blocks: GridBlocks,
        nodes: GridNodes,
        colliders: ColliderRows,
        normals: ColliderNormals,
        friction: vd.TensorView[REAL, (vd.dyn,), vd.read],
        contacts: PointContacts,
        solve: ContactSolve,
        node: NodeSolve,
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
        stats: vd.TensorView[vd.u32, (STATS,), vd.read_write],
        reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
        body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read_write],
        body: BodySolve,
        system: SystemSolve,
    ) -> None:
        count = np.uint32(self.points)
        point_grid = self.point_grid
        collider_count = np.uint32(self.colliders)
        collider_grid = self.collider_grid
        if self.colliders:
            span_colliders(
                colliders,
                settings,
                collider_count,
                grid=collider_grid,
                specializations=self.specializations,
            )
        node_groups, occupied = self.grid(
            state.x, model.material, settings, blocks, stats
        )
        transfers = vd.storage.zeros(
            dtype=self.real, shape=(self.points, TRANSFER_FIELDS)
        )
        point_transfers(
            state,
            model,
            settings,
            transfers,
            count,
            grid=point_grid,
            specializations=self.specializations,
        )
        gather_nodes(
            state.x,
            model.mass,
            transfers,
            blocks,
            settings,
            nodes,
            grid=node_groups,
            specializations=self.specializations,
        )
        self.contact(
            state.x,
            model,
            blocks,
            nodes,
            colliders,
            normals,
            friction,
            settings,
            contacts,
            solve,
            node,
            node_groups,
            occupied,
            stats,
            reactions,
            body_offsets,
            body_members,
            bodies,
            body,
            system,
        )
        grid_to_points(
            state,
            model,
            blocks,
            nodes.v,
            settings,
            count,
            grid=point_grid,
            specializations=self.specializations,
        )
        volumes = vd.storage.zeros(
            dtype=self.real, shape=(self.capacity * BLOCK_NODES,)
        )
        node_volumes(
            state,
            model,
            blocks,
            settings,
            volumes,
            grid=node_groups,
            specializations=self.specializations,
        )
        point_flow(
            state,
            model,
            blocks,
            volumes,
            settings,
            count,
            grid=point_grid,
            specializations=self.specializations,
        )
        if self.colliders:
            advance_colliders(
                colliders,
                collider_count,
                grid=collider_grid,
                specializations=self.specializations,
            )


class CoupledMaterial:
    """What a continuum's world shares with the colliders it touches, as `DeformablePool` holds them: the
    collider tables, their poses and friction, the responding bodies' rows and frames and the responding systems'
    tables (`continuum_contact.SystemSolve`). A collider's pose is its frame where the next step starts, and each of
    `bodies` lists the colliders moving with one frame, a body's or a link's; `friction` is each collider's
    coefficient. Each of `articulations` lists the frames of one articulation of at most `dofs` dofs, whose tables
    its loader writes before each step, and every other frame is a free body's, its tables from its row. The world
    holds `systems` systems, by default the articulations and the free frames; one past those has no frames or
    dofs. A subclass holds `real`, `cooked`, `options` (with `ground_friction`) and `state` (with `x` and `v`)."""

    def _couple(
        self,
        colliders,
        friction,
        bodies,
        articulations,
        dofs,
        capacity,
        systems,
    ) -> None:
        real = self.real
        dtype = _NUMPY[real]

        def reals(array) -> vd.storage.TensorStorage:
            return vd.storage.from_numpy(
                np.ascontiguousarray(array, dtype=dtype)
            )

        def ints(array) -> vd.storage.TensorStorage:
            return vd.storage.from_numpy(
                np.ascontiguousarray(array, dtype=np.int32)
            )

        def zeros(shape):
            return vd.storage.zeros(dtype=real, shape=shape)

        if capacity is None:
            capacity = ColliderCapacity.fitting(colliders, bodies)
        self.capacity = capacity
        slots = max(capacity.colliders, 1)
        self._colliders_storage(colliders, bodies, friction, reals, ints, slots)
        self.reactions = reals(np.zeros((slots, 6)))
        rows = max(capacity.bodies, 1)
        self.bodies = reals(np.zeros((rows, BODY_FIELDS)))
        owner = np.full(slots, -1)
        for b, members in enumerate(bodies):
            owner[list(members)] = b
        self.body_solve = BodySolve(
            change=zeros((rows, 6)),
            direction=zeros((rows, 6)),
            mapped=zeros((rows, 6)),
            conjugate=zeros((rows, 6)),
            owner=ints(owner),
            shares=zeros((slots, 6)),
            frame_shares=zeros((rows, SHARE_FIELDS)),
        )
        jointed = {f for frames in articulations for f in frames}
        members = [list(frames) for frames in articulations] + [
            [f] for f in range(len(bodies)) if f not in jointed
        ]
        self.articulation_count = len(articulations)
        self.system_count = len(members)
        if systems is None:
            systems = self.system_count
        if systems < self.system_count:
            raise ValueError(
                f"{self.system_count} responding systems exceed the capacity of {systems}"
            )
        self.system_capacity = systems
        self.width = max(6, int(dofs)) if systems else 1
        systems = max(systems, 1)
        triangle = self.width * (self.width + 1) // 2
        live = self.system_count - self.articulation_count
        self.free = ints(
            [-1] * self.articulation_count
            + [1] * live
            + [-1] * (systems - self.system_count)
        )
        self.system_solve = SystemSolve(
            dofs=ints(np.zeros(systems)),
            offsets=ints(
                np.cumsum(
                    [0]
                    + [len(frames) for frames in members]
                    + [0] * (systems - len(members))
                )
            ),
            members=ints(
                [f for frames in members for f in frames]
                + [0] * (rows - len(jointed) - live)
            ),
            mass=zeros((systems, triangle)),
            inverse=zeros((systems, triangle)),
            jacobian=zeros((rows, 6, self.width)),
            change=zeros((systems, self.width)),
            direction=zeros((systems, self.width)),
            gradient=zeros((systems, self.width)),
            residual=zeros((systems, self.width)),
            precond=zeros((systems, self.width)),
            conjugate=zeros((systems, self.width)),
            product=zeros((systems, self.width)),
            hessian=zeros((systems, triangle)),
            sums=zeros((systems, NODE_PARTIALS)),
            taken=zeros((systems, self.width)),
            moved=zeros((systems, self.width)),
        )

    def _start_step(self) -> None:
        """Clears the colliders' reactions and what the systems took, and writes the free bodies' tables from their
        rows."""
        if self.capacity.colliders:
            clear_reactions(
                self.reactions,
                np.uint32(self.capacity.colliders),
                grid=(
                    max(-(-self.capacity.colliders // REACTION_LANES), 1),
                    1,
                    1,
                ),
                specializations={REAL: self.real},
            )
        if self.system_capacity:
            system = self.system_solve
            free_systems(
                self.bodies,
                self.free,
                system.offsets,
                system.members,
                system.dofs,
                system.mass,
                system.inverse,
                system.jacobian,
                system.taken,
                system.moved,
                np.int32(self.width),
                np.uint32(self.system_capacity),
                grid=(-(-self.system_capacity // CONTACT_LANES), 1, 1),
                specializations={REAL: self.real},
            )

    def _colliders_storage(
        self, colliders, bodies, friction, reals, ints, slots
    ) -> None:
        tables = collider_tables(colliders, bodies, self.capacity)
        self.colliders = ColliderRows(
            vertices=reals(tables["vertices"]),
            triangles=ints(tables["triangles"]),
            sides=reals(tables["sides"]),
            neighbor_offsets=ints(tables["neighbor_offsets"]),
            neighbors=ints(tables["neighbors"]),
            bounds=reals(tables["bounds"]),
            links=ints(tables["links"]),
            roots=ints(tables["roots"]),
            spans=reals(np.zeros((slots, SPAN_FIELDS))),
            motion=reals(
                np.tile(pose_row(np.zeros(3), (1.0, 0.0, 0.0, 0.0)), (slots, 1))
            ),
        )
        edges, corners = pseudo_normals(
            tables["vertices"], tables["triangles"][:, :3]
        )
        self.normals = ColliderNormals(
            edges=reals(edges), corners=reals(corners)
        )
        coefficients = np.full(slots, self.options.ground_friction)
        coefficients[: len(friction)] = friction
        self.friction = reals(coefficients)
        self.body_offsets = ints(tables["body_offsets"])
        self.body_members = ints(tables["body_members"])
        self.collider_count = len(colliders)
        self.body_count = len(bodies)

    # ---- colliders and bodies, as `deformable_pool.DeformablePool`'s ---------------------------------------------

    def set_collider_pose(
        self,
        index: int,
        position,
        orientation=(1.0, 0.0, 0.0, 0.0),
        linear=(0.0, 0.0, 0.0),
        angular=(0.0, 0.0, 0.0),
    ) -> None:
        row = pose_row(position, orientation, linear, angular)
        self.colliders.motion[index : index + 1] = row[None].astype(
            _NUMPY[self.real]
        )

    def set_body(
        self, index: int, mass: float, inertia, center, linear=(0.0, 0.0, 0.0)
    ) -> None:
        row = np.zeros(BODY_FIELDS)
        if mass > 0.0:
            row[BODY_INVERSE_MASS] = 1.0 / mass
            i = np.linalg.inv(np.asarray(inertia, dtype=np.float64))
            row[BODY_INVERSE_INERTIA : BODY_INVERSE_INERTIA + 6] = i[
                [0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]
            ]
        row[BODY_CENTER : BODY_CENTER + 3] = center
        row[BODY_LINEAR : BODY_LINEAR + 3] = linear
        self.bodies[index : index + 1] = row[None].astype(_NUMPY[self.real])

    @property
    def body_rows(self) -> np.ndarray:
        return self.bodies.to_numpy()[: self.body_count].astype(np.float64)

    @property
    def poses(self) -> np.ndarray:
        return self.colliders.motion.to_numpy()[: self.collider_count].astype(
            np.float64
        )

    @property
    def positions(self) -> np.ndarray:
        return self.state.x.to_numpy().astype(np.float64)

    @property
    def velocities(self) -> np.ndarray:
        return self.state.v.to_numpy().astype(np.float64)

    def set_state(self, positions=None, velocities=None, affine=None) -> None:
        dtype = _NUMPY[self.real]
        n = self.cooked.points
        if positions is not None:
            self.state.x[0:n] = np.asarray(positions, dtype=dtype)
        if velocities is not None:
            self.state.v[0:n] = np.asarray(velocities, dtype=dtype)
        if affine is not None:
            self.state.affine[0:n] = np.asarray(affine, dtype=dtype)


class ContinuumWorld(CoupledMaterial):
    """Cooked continuum material on the device, the colliders it touches (`CoupledMaterial`) and its MLS-MPM step.
    Each substep's contact solve takes the responding systems' changes of velocity as unknowns. The grid holds at
    most `blocks` active blocks, by default four times what the points need where they start."""

    def __init__(
        self,
        cooked: CookedContinuum,
        real=None,
        options: ContinuumOptions | None = None,
        colliders: Sequence[ColliderMesh] = (),
        friction: Sequence[float] = (),
        bodies: Sequence[Sequence[int]] = (),
        articulations: Sequence[Sequence[int]] = (),
        dofs: int = 0,
        capacity: ColliderCapacity | None = None,
        blocks: int | None = None,
        systems: int | None = None,
    ) -> None:
        real = device_real(real)
        self.cooked = cooked
        self.real = real
        self.options = ContinuumOptions() if options is None else options
        dtype = _NUMPY[real]
        n = cooked.points

        def reals(array) -> vd.storage.TensorStorage:
            return vd.storage.from_numpy(
                np.ascontiguousarray(array, dtype=dtype)
            )

        def ints(array) -> vd.storage.TensorStorage:
            return vd.storage.from_numpy(
                np.ascontiguousarray(array, dtype=np.int32)
            )

        def zeros(shape, of=None):
            return vd.storage.zeros(
                dtype=real if of is None else of, shape=shape
            )

        identity = np.tile(np.eye(3), (n, 1, 1))
        self.state = ContinuumState(
            x=reals(cooked.positions),
            v=reals(cooked.velocities),
            affine=reals(np.zeros((n, 3, 3))),
            deformation=reals(identity),
            plastic=reals(np.ones(n)),
        )
        self.model = ContinuumModel(
            mass=reals(cooked.mass),
            volume=reals(cooked.volume),
            material=ints(cooked.material),
            materials=reals(cooked.materials),
        )
        self.capacity_blocks = (
            int(blocks) if blocks is not None else 4 * occupied_blocks(cooked)
        )
        cap = self.capacity_blocks
        nodes = cap * BLOCK_NODES
        self.blocks = GridBlocks(
            order=zeros((n,), vd.u32),
            point_block=zeros((n,), vd.i32),
            occupied=zeros((cap,), vd.u32),
            ranges=zeros((cap, 2), vd.u32),
            cells=zeros((cap, BLOCK_NODES + 1), vd.u32),
            active=zeros((cap,), vd.u32),
            sources=zeros((cap, NEIGHBORS), vd.i32),
            targets=zeros((cap, NEIGHBORS), vd.i32),
            counts=zeros((2,), vd.u32),
        )
        self.nodes = GridNodes(
            mass=zeros((nodes,)), free=zeros((nodes, 3)), v=zeros((nodes, 3))
        )
        self.contacts = PointContacts(
            records=zeros((n, CONTACT_SLOTS, SLOT_FIELDS)),
            counts=zeros((n,), vd.u32),
            delassus=zeros((n,)),
        )
        contact_groups = -(-n // GRID_LANES)
        self.solve = ContactSolve(
            slots=zeros((n,), vd.u32),
            points=zeros((n,), vd.u32),
            total=zeros((1,), vd.u32),
            cells=zeros((cap, BLOCK_NODES + 1), vd.u32),
            impulse=zeros((n, 3)),
            stiffness=zeros((n, 6)),
            frame=zeros((n,), vd.i32),
            held=zeros((n, 6)),
            product=zeros((n, 3)),
            hessians=zeros((n, CONTACT_SLOTS, 6)),
            slot_product=zeros((n, CONTACT_SLOTS, 3)),
            cone=zeros((n, CONTACT_SLOTS, 3)),
            velocity=zeros((n, CONTACT_SLOTS, 3)),
            change=zeros((n, CONTACT_SLOTS, 3)),
            partials=zeros((contact_groups, 2)),
            state=zeros((SOLVE_FIELDS,)),
        )
        self.node_solve = NodeSolve(
            direction=zeros((nodes, 3)),
            residual=zeros((nodes, 3)),
            precond=zeros((nodes, 3)),
            conjugate=zeros((nodes, 3)),
            product=zeros((nodes, 3)),
            inverse=zeros((nodes, 6)),
            frame=zeros((nodes,), vd.i32),
            spring=zeros((nodes, 6)),
            schur=zeros((nodes, 6)),
            held=zeros((nodes, 3)),
            partials=zeros((cap, NODE_PARTIALS)),
        )
        self.stats_storage = zeros((STATS,), vd.u32)
        self.settings = zeros((CONTINUUM_SETTINGS,))
        self._couple(
            colliders, friction, bodies, articulations, dofs, capacity, systems
        )
        self.h = 0.0
        self.substeps = 0
        self.substep_module: ContinuumSubstep | None = None

    def substep_arguments(self) -> tuple:
        """The substep Program's arguments, in `ContinuumSubstep.forward`'s order."""
        return (
            self.state,
            self.model,
            self.blocks,
            self.nodes,
            self.colliders,
            self.normals,
            self.friction,
            self.contacts,
            self.solve,
            self.node_solve,
            self.settings,
            self.stats_storage,
            self.reactions,
            self.body_offsets,
            self.body_members,
            self.bodies,
            self.body_solve,
            self.system_solve,
        )

    def module(self) -> ContinuumSubstep:
        if self.substep_module is None:
            session = vd.current_session()
            serial = session is not None and session.arch == vd.cpu
            self.substep_module = ContinuumSubstep(
                self.real,
                self.cooked.points,
                self.capacity_blocks,
                self.capacity.colliders,
                self.capacity.bodies,
                self.system_capacity,
                self.options,
                serial,
            )
        return self.substep_module

    def step(self, dt: float) -> None:
        """One step of the static substep count for `dt`, each with the colliders where they are at its start."""
        substeps = substep_count(self.cooked, self.options, dt)
        h = dt / substeps
        if h != self.h:
            self.settings[0:CONTINUUM_SETTINGS] = continuum_settings(
                self.options, self.cooked, h
            ).astype(_NUMPY[self.real])
            self.h = h
            self.substeps = substeps
        self._start_step()
        module = self.module()
        arguments = self.substep_arguments()
        for _ in range(substeps):
            module(*arguments)

    # ---- readbacks ---------------------------------------------------------------------------------------------------

    @property
    def deformations(self) -> np.ndarray:
        return self.state.deformation.to_numpy().astype(np.float64)

    @property
    def plastic(self) -> np.ndarray:
        return self.state.plastic.to_numpy().astype(np.float64)

    def stats(self) -> dict[str, int]:
        """The most active blocks any substep wanted, the points out of the grid's key range, and the most contact
        points and Newton iterations any substep took, since the world was made."""
        s = self.stats_storage.to_numpy()
        return {
            "blocks": int(s[STAT_BLOCKS]),
            "lost": int(s[STAT_LOST]),
            "contacts": int(s[STAT_CONTACTS]),
            "iterations": int(s[STAT_ITERATIONS]),
        }

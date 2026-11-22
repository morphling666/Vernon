"""The pooled granular continua of every world (world.md 5): material points in world-major slabs of a capacity tier
(`ContinuumTier`), stepped together by one Mixed MPM step (`mixed_step.MixedSubstep`), the spawn kernels that fill a
region with points on the device, and the host's allocator of each world's rows.

A region is a box, a sphere or a capsule (its axis along its frame's z) at a pose. Its points sit on a lattice of
`spacing / per_axis` pitch centered in the region, a box's stretched to fill it exactly; a round region keeps the
lattice cells whose centers lie within it, tested in whole half-pitches against a threshold the host stages in the
device's precision, so the host's count and the device's agree. The host takes the count's rows from the world's
slab and a material row, stages the region, and the spawn Program writes the points; a despawn empties the rows
(material -1), which the grid then skips. Each world steps against its own colliders, gravity and ground (its
row of `worlds`), so a spawn or a despawn changes no other world's points.

The coupling with the rigid world runs on the device as the deformables' does (`deformable_coupling`): the open
Program selects each world's colliders from the collider library and gives each slot its friction and its frame,
the close Program moves the colliders over the interval, loads the responding bodies' rows and writes every
world's systems, and the respond Program hands each free body its pose and velocity. An articulation's links
respond within the step through its system, whose tables come from the rigid step (`TreeRows`); the host adds what
each tree's system took (`system.taken`, `system.moved`, `pool_systems.tree`) to its velocities and configuration.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Sequence

import numpy as np
import vernon_dsl as vd
from vernon_dsl import lib

from .continuum import (
    BLOCK_NODES,
    MATERIAL_FIELDS,
    MAX_WORLDS,
    NEIGHBORS,
    SET_MARGIN,
    STAT_BLOCKS,
    STAT_CONTACTS,
    STAT_ITERATIONS,
    STAT_LOST,
    STATS,
    ContinuumModel,
    GridBlocks,
)
from .continuum_contact import (
    CONTACT_SLOTS,
    NODE_PARTIALS,
    SHARE_FIELDS,
    SLOT_FIELDS,
    BodySolve,
    ColliderNormals,
    PointContacts,
    SystemSolve,
    pseudo_normals,
)
from .continuum_cook import Material
from .deformable_contact import (
    BODY_CENTER,
    BODY_FIELDS,
    BODY_INVERSE_MASS,
    NO_COLLIDERS,
    REACTION_LANES,
    SPAN_FIELDS,
    ColliderCapacity,
    ColliderMesh,
    ColliderRows,
    clear_reactions,
    collider_tables,
    free_system,
    pose_row,
)
from .deformable_coupling import (
    BLOCKS,
    BODIES,
    COUPLING_SETTINGS,
    CPL_ELAPSED,
    CPL_INTERVAL,
    EXTENT_FIELDS,
    EXTENT_HIGH,
    EXTENT_LOW,
    EXTENT_SPEED,
    FAR,
    SLOTS,
    START_FIELDS,
    CouplingRows,
    LibraryRows,
    RigidRows,
    capture_starts,
    load_bodies,
    place_members,
    respond_bodies,
    rest_colliders,
    select_colliders,
    shape_motion,
)
from .deformable_pool import Ranges
from .ground import FLAT_GROUND, Plane
from .mixed_device import (
    ANDERSON_CAP,
    COLORS,
    CONE_FIELDS,
    DOT_GROUPS,
    NORMAL_ENTRIES,
    SETTINGS,
    Cells,
    Cones,
    Mix,
    Nodes,
    Systems,
)
from .mixed_mpm import LIGHTEST
from .mixed_step import (
    MIXED_SETTINGS,
    MIXED_WORLD_FIELDS,
    NO_CONE,
    WARM_COLLIDER,
    WARM_FIELDS,
    WORLD_GROUND_FRICTION,
    MixedContinuumOptions,
    MixedState,
    MixedSubstep,
    mixed_settings,
    world_row,
)
from .spatial import REAL, device_real
from .template import GRAVITY

SPAWN_LANES = 64
COUPLING_LANES = 64

REGION_BOX = 0
REGION_SPHERE = 1
REGION_CAPSULE = 2

# A staged region's integers: its first row and its points, its lattice's cells along each axis, its kind, a
# capsule's half-length in half-pitches, and its material row.
STAGE_FIRST = 0
STAGE_COUNT = 1
STAGE_CELLS = 2
STAGE_KIND = 5
STAGE_AXIAL = 6
STAGE_MATERIAL = 7
STAGE_FIELDS = 8
# Its reals: its rotation (row-major) and translation, its points' velocity, its lattice's pitch along each axis, a
# round region's squared radius in half-pitches, each point's mass and volume, and its material's row.
STAGE_ROTATION = 0
STAGE_TRANSLATION = 9
STAGE_VELOCITY = 12
STAGE_PITCH = 15
STAGE_THRESHOLD = 18
STAGE_MASS = 19
STAGE_VOLUME = 20
STAGE_ROW = 21
STAGE_REALS = STAGE_ROW + MATERIAL_FIELDS

# A despawn's rows: the first and how many.
CLEAR_FIRST = 0
CLEAR_COUNT = 1
CLEAR_FIELDS = 2


@dataclass(frozen=True)
class ContinuumTier:
    """The capacities a pooled continuum cooks for. Every pool is `worlds` world-major slabs. Per world: `points`
    material points, `blocks` grid blocks, `regions` spawned regions (each its material row) and the `colliders`
    (`ColliderCapacity`: slots, responding bodies, an articulation's dofs, and library entries, vertices and
    triangles per world, as many again shared by every world). `lattice` bounds the lattice cells of one spawn."""

    worlds: int = 1
    points: int = 0
    blocks: int = 0
    regions: int = 0
    lattice: int = 0
    colliders: ColliderCapacity = NO_COLLIDERS

    def __post_init__(self) -> None:
        if not 1 <= self.worlds <= MAX_WORLDS:
            raise ValueError(
                f"a tier holds 1 to {MAX_WORLDS} worlds, not {self.worlds}"
            )
        if (
            self.points < 1
            or self.blocks < 1
            or self.regions < 1
            or self.lattice < 1
        ):
            raise ValueError(
                "a tier holds points, blocks, regions and a spawn's lattice"
            )

    @property
    def all_points(self) -> int:
        return self.worlds * self.points

    @property
    def capacity_blocks(self) -> int:
        return self.worlds * self.blocks

    @property
    def slots(self) -> int:
        return self.worlds * self.colliders.colliders

    @property
    def frames(self) -> int:
        """The responding bodies over every world, each a system's frame."""
        return self.worlds * self.colliders.bodies

    @property
    def width(self) -> int:
        """A system's dofs, 1 without responding bodies."""
        return self.colliders.width if self.frames else 1

    @property
    def entries(self) -> int:
        return (self.worlds + 1) * self.colliders.library

    @property
    def library_capacity(self) -> ColliderCapacity:
        """The collider tables' capacity: every library entry's mesh."""
        c = self.colliders
        return ColliderCapacity(
            self.entries,
            (self.worlds + 1) * c.vertices,
            (self.worlds + 1) * c.triangles,
        )


@vd.params
class RegionStaging:
    """A spawn's region (`STAGE_*`)."""

    counts: vd.TensorView[vd.i32, (STAGE_FIELDS,), vd.read]
    reals: vd.TensorView[REAL, (STAGE_REALS,), vd.read]


@vd.params
class PoolSystems:
    """Per system whether it is a free body's (1, else -1) and the tree row it moves (-1 for none)."""

    free: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    tree: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


@vd.params
class TreeRows:
    """The articulations' tables as the rigid step's last substep left them, per tree row (`RigidRows.link`'s first
    column): its dofs, its inertia `A` and `L^-1` for `A = L L^T` (packed lower triangles), per dof its motion column
    (spin, then the push of the tree root's origin) and the links it moves (first, end), and per link its tree
    root's origin."""

    dofs: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    mass: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read]
    inverse: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read]
    columns: vd.TensorView[REAL, (vd.dyn, vd.dyn, 6), vd.read]
    dof_links: vd.TensorView[vd.i32, (vd.dyn, vd.dyn, 2), vd.read]
    roots: vd.TensorView[REAL, (vd.dyn, vd.dyn, 3), vd.read]


@vd.params
class BodyOwners:
    """`BodySolve.owner`, the one field of it the opening writes."""

    owner: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


def _groups(count: int, lanes: int = COUPLING_LANES) -> tuple[int, int, int]:
    return (max(-(-count // lanes), 1), 1, 1)


# ---- spawning ---------------------------------------------------------------------------------------------------------


@vd.func
def lattice_cell(staging, index):
    """Lattice cell `index`'s coordinates (x slowest) and its offsets from the lattice's middle in half-pitches."""
    nx = staging.counts[STAGE_CELLS]
    ny = staging.counts[STAGE_CELLS + 1]
    nz = staging.counts[STAGE_CELLS + 2]
    a = index // (ny * nz)
    b = (index // nz) % ny
    c = index % nz
    return 2 * a + 1 - nx, 2 * b + 1 - ny, 2 * c + 1 - nz


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def region_flags(
    staging: RegionStaging,
    flags: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Whether each lattice cell's center lies in the region: every cell of a box; a round region's within its
    threshold of its axis segment, in half-pitches."""
    i = gid[0]
    if i < capacity:
        cells = (
            staging.counts[STAGE_CELLS]
            * staging.counts[STAGE_CELLS + 1]
            * staging.counts[STAGE_CELLS + 2]
        )
        inside = 0
        index = vd.i32(i)
        if index < cells:
            dx, dy, dz = lattice_cell(staging, index)
            axial = vd.max(vd.abs(dz) - staging.counts[STAGE_AXIAL], 0)
            reach = REAL(dx * dx + dy * dy + axial * axial)
            within = reach <= staging.reals[STAGE_THRESHOLD]
            if staging.counts[STAGE_KIND] == REGION_BOX or within:
                inside = 1
        flags[i] = vd.u32(inside)


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def spawn_points(
    staging: RegionStaging,
    state: MixedState,
    model: ContinuumModel,
    live: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The region's `j`-th point at its `j`-th live lattice cell's center placed by its pose, moving at its
    velocity, undeformed and without warm starts."""
    j = gid[0]
    if j < capacity:
        if vd.i32(j) < staging.counts[STAGE_COUNT]:
            dx, dy, dz = lattice_cell(staging, vd.i32(live[j]))
            r = staging.reals
            local = vd.Vector(
                [
                    REAL(dx) * 0.5 * r[STAGE_PITCH],
                    REAL(dy) * 0.5 * r[STAGE_PITCH + 1],
                    REAL(dz) * 0.5 * r[STAGE_PITCH + 2],
                ]
            )
            rotation = vd.Matrix(
                [
                    [
                        r[STAGE_ROTATION],
                        r[STAGE_ROTATION + 1],
                        r[STAGE_ROTATION + 2],
                    ],
                    [
                        r[STAGE_ROTATION + 3],
                        r[STAGE_ROTATION + 4],
                        r[STAGE_ROTATION + 5],
                    ],
                    [
                        r[STAGE_ROTATION + 6],
                        r[STAGE_ROTATION + 7],
                        r[STAGE_ROTATION + 8],
                    ],
                ]
            )
            translation = vd.Vector(
                [
                    r[STAGE_TRANSLATION],
                    r[STAGE_TRANSLATION + 1],
                    r[STAGE_TRANSLATION + 2],
                ]
            )
            velocity = vd.Vector(
                [
                    r[STAGE_VELOCITY],
                    r[STAGE_VELOCITY + 1],
                    r[STAGE_VELOCITY + 2],
                ]
            )
            p = staging.counts[STAGE_FIRST] + vd.i32(j)
            x = rotation @ local + translation
            for k in vd.static(range(3)):
                vd.scatter(state.x, (p, k), x[k])
                vd.scatter(state.v, (p, k), velocity[k])
                for col in vd.static(range(3)):
                    vd.scatter(state.affine, (p, k, col), REAL(0.0))
            for k in vd.static(range(6)):
                vd.scatter(state.stress, (p, k), REAL(0.0))
            for s in vd.static(range(CONTACT_SLOTS)):
                vd.scatter(state.warm, (p, s, WARM_COLLIDER), REAL(NO_CONE))
                for k in vd.static(range(1, WARM_FIELDS)):
                    vd.scatter(state.warm, (p, s, k), REAL(0.0))
            vd.scatter(model.mass, p, r[STAGE_MASS])
            vd.scatter(model.volume, p, r[STAGE_VOLUME])
            vd.scatter(model.material, p, staging.counts[STAGE_MATERIAL])


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def spawn_material(
    staging: RegionStaging,
    model: ContinuumModel,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The region's material row."""
    if gid[0] == 0:
        m = staging.counts[STAGE_MATERIAL]
        for k in vd.static(range(MATERIAL_FIELDS)):
            vd.scatter(model.materials, (m, k), staging.reals[STAGE_ROW + k])


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def clear_points(
    clear: vd.TensorView[vd.i32, (CLEAR_FIELDS,), vd.read],
    state: MixedState,
    model: ContinuumModel,
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Empties the despawned rows: no material, still, massless."""
    j = gid[0]
    if j < capacity:
        if vd.i32(j) < clear[CLEAR_COUNT]:
            p = clear[CLEAR_FIRST] + vd.i32(j)
            for k in vd.static(range(3)):
                vd.scatter(state.x, (p, k), REAL(0.0))
                vd.scatter(state.v, (p, k), REAL(0.0))
            vd.scatter(model.mass, p, REAL(0.0))
            vd.scatter(model.volume, p, REAL(0.0))
            vd.scatter(model.material, p, -1)


class SpawnRegion(vd.Module):
    """Fills a staged region with points (module docstring)."""

    def __init__(self, real, tier: ContinuumTier) -> None:
        super().__init__()
        self.real = real
        self.tier = tier
        self.live_cells = lib.Compact(tier.lattice)

    def forward(
        self, staging: RegionStaging, state: MixedState, model: ContinuumModel
    ) -> None:
        lattice = self.tier.lattice
        flags = vd.storage.zeros(dtype=vd.u32, shape=(lattice,))
        live = vd.storage.zeros(dtype=vd.u32, shape=(lattice,))
        region_flags(
            staging,
            flags,
            np.uint32(lattice),
            grid=_groups(lattice, SPAWN_LANES),
            specializations={REAL: self.real},
        )
        self.live_cells(flags, live)
        spawn_points(
            staging,
            state,
            model,
            live,
            np.uint32(lattice),
            grid=_groups(lattice, SPAWN_LANES),
            specializations={REAL: self.real},
        )
        spawn_material(
            staging, model, grid=(1, 1, 1), specializations={REAL: self.real}
        )


class ClearRegion(vd.Module):
    """Empties a despawned region's rows."""

    def __init__(self, real, tier: ContinuumTier) -> None:
        super().__init__()
        self.real = real
        self.tier = tier

    def forward(
        self,
        clear: vd.TensorView[vd.i32, (CLEAR_FIELDS,), vd.read],
        state: MixedState,
        model: ContinuumModel,
    ) -> None:
        points = self.tier.points
        clear_points(
            clear,
            state,
            model,
            np.uint32(points),
            grid=_groups(points, SPAWN_LANES),
            specializations={REAL: self.real},
        )


# ---- coupling ---------------------------------------------------------------------------------------------------------


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def bound_points(
    state: MixedState,
    model: ContinuumModel,
    coupling: CouplingRows,
    points: vd.i32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each world's points' extent (`EXTENT_*`) over its slab of `points` rows."""
    w = vd.i32(gid[0])
    if w < vd.i32(count):
        low = vd.Vector([REAL(FAR), REAL(FAR), REAL(FAR)])
        high = -low
        speed = REAL(-1.0)
        for i in range(w * points, (w + 1) * points):
            if model.material[i] >= 0:
                x = state.x[i]
                low = vd.min(low, x)
                high = vd.max(high, x)
                u = state.v[i]
                speed = vd.max(speed, vd.sqrt(vd.dot(u, u)))
        for k in vd.static(range(3)):
            coupling.extents[w, EXTENT_LOW + k] = low[k]
            coupling.extents[w, EXTENT_HIGH + k] = high[k]
        coupling.extents[w, EXTENT_SPEED] = speed


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def slot_tables(
    rigid: RigidRows,
    coupling: CouplingRows,
    body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    body: BodyOwners,
    friction: vd.TensorView[REAL, (vd.dyn,), vd.read_write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """World `w`'s slots' friction, their shapes', and frames, their responding bodies' (-1 for none)."""
    w = vd.i32(gid[0])
    if w < vd.i32(count):
        for s in range(SLOTS):
            c = w * SLOTS + s
            row = coupling.slot_shapes[c]
            coefficient = REAL(0.0)
            if row >= 0:
                coefficient = rigid.shape_friction[row]
            vd.scatter(friction, c, coefficient)
            vd.scatter(body.owner, c, -1)
        for g in range(BODIES):
            y = w * BODIES + g
            for at in range(body_offsets[y], body_offsets[y + 1]):
                vd.scatter(body.owner, body_members[at], y)


@vd.func
def clear_system(system, pool_systems, y, width):
    vd.scatter(system.dofs, y, 0)
    vd.scatter(pool_systems.free, y, -1)
    vd.scatter(pool_systems.tree, y, -1)
    for e in range(width):
        vd.scatter(system.taken, (y, e), REAL(0.0))
        vd.scatter(system.moved, (y, e), REAL(0.0))


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def world_systems(
    rigid: RigidRows,
    coupling: CouplingRows,
    trees: TreeRows,
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    system: SystemSolve,
    pool_systems: PoolSystems,
    width: vd.i32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """World `w`'s systems over its rows `[w BODIES, (w + 1) BODIES)` and its frames' slab of members: per tree among
    its responding bodies one system of its links' frames, its tables from `trees` and each frame's Jacobian from
    the dofs' columns about its center; then per free body with mass one (`free_system`); then one without dofs
    holding the frames left, held to their motion, and empty ones to the slab's end. A tree of no dofs or more
    than `width` holds its frames."""
    w = vd.i32(gid[0])
    if w < vd.i32(count):
        first = w * BODIES
        end = first + BODIES
        y = first
        m = first
        vd.scatter(system.offsets, first, first)
        assigned = vd.tensor.zeros(vd.i32, (BODIES,))
        for g in range(BODIES):
            b = coupling.body_rows[first + g]
            tree = -1
            if b >= 0:
                tree = rigid.link[b, 0]
            n = 0
            if tree >= 0 and assigned[g] == 0:
                n = trees.dofs[tree]
            if n > 0 and n <= width:
                clear_system(system, pool_systems, y, width)
                vd.scatter(system.dofs, y, n)
                vd.scatter(pool_systems.tree, y, tree)
                for e in range(n * (n + 1) // 2):
                    vd.scatter(system.mass, (y, e), trees.mass[tree, e])
                    vd.scatter(system.inverse, (y, e), trees.inverse[tree, e])
                for h in range(g, BODIES):
                    f = first + h
                    other = coupling.body_rows[f]
                    joined = False
                    if other >= 0:
                        joined = rigid.link[other, 0] == tree
                    if joined:
                        assigned = assigned.at[h].set(1)
                        vd.scatter(system.members, m, f)
                        m += 1
                        link = rigid.link[other, 1]
                        root = trees.roots[tree, link]
                        arm = vd.Vector(
                            [
                                bodies[f, BODY_CENTER],
                                bodies[f, BODY_CENTER + 1],
                                bodies[f, BODY_CENTER + 2],
                            ]
                        ) - vd.Vector([root[0], root[1], root[2]])
                        for e in range(width):
                            column = trees.columns[tree, 0] * 0.0
                            if e < n:
                                if (
                                    link >= trees.dof_links[tree, e, 0]
                                    and link < trees.dof_links[tree, e, 1]
                                ):
                                    column = trees.columns[tree, e]
                            spin = vd.Vector([column[0], column[1], column[2]])
                            push = vd.Vector(
                                [column[3], column[4], column[5]]
                            ) + vd.cross(spin, arm)
                            for k in vd.static(range(3)):
                                vd.scatter(system.jacobian, (f, k, e), spin[k])
                                vd.scatter(
                                    system.jacobian, (f, 3 + k, e), push[k]
                                )
                y += 1
                vd.scatter(system.offsets, y, m)
            elif tree >= 0 and assigned[g] == 0:
                for h in range(g, BODIES):
                    other = coupling.body_rows[first + h]
                    if other >= 0:
                        if rigid.link[other, 0] == tree:
                            assigned = assigned.at[h].set(2)
        for g in range(BODIES):
            f = first + g
            b = coupling.body_rows[f]
            loose = False
            if b >= 0 and assigned[g] == 0:
                loose = (
                    rigid.link[b, 0] < 0 and bodies[f, BODY_INVERSE_MASS] > 0.0
                )
            if loose:
                assigned = assigned.at[g].set(1)
                vd.scatter(system.members, m, f)
                m += 1
                vd.scatter(system.offsets, y + 1, m)
                vd.scatter(pool_systems.tree, y, -1)
                vd.scatter(pool_systems.free, y, 1)
                free_system(
                    bodies,
                    pool_systems.free,
                    system.offsets,
                    system.members,
                    system.dofs,
                    system.mass,
                    system.inverse,
                    system.jacobian,
                    system.taken,
                    system.moved,
                    width,
                    y,
                )
                y += 1
        for g in range(BODIES):
            if assigned[g] != 1:
                vd.scatter(system.members, m, first + g)
                m += 1
        for r in range(BODIES):
            row = first + r
            if row >= y:
                clear_system(system, pool_systems, row, width)
                vd.scatter(system.offsets, row + 1, end)


class OpenContinuum(vd.Module):
    """A coupling interval opens: each world's points' extent, its colliders, ground and responding bodies from
    the library (`select_colliders`), each slot's friction and frame, and the colliders at rest where their bodies
    start."""

    def __init__(self, real, tier: ContinuumTier) -> None:
        super().__init__()
        self.real = real
        self.tier = tier
        c = tier.colliders
        self.scan = lib.ExclusiveScan(tier.frames + 1, vd.i32)
        self.specializations = {
            REAL: real,
            SLOTS: c.colliders,
            BODIES: c.bodies,
            BLOCKS: 0,
        }
        self.slot_specializations = {
            REAL: real,
            SLOTS: c.colliders,
            BODIES: c.bodies,
        }

    def forward(
        self,
        state: MixedState,
        model: ContinuumModel,
        rigid: RigidRows,
        library: LibraryRows,
        coupling: CouplingRows,
        colliders: ColliderRows,
        worlds: vd.TensorView[
            REAL, (vd.dyn, MIXED_WORLD_FIELDS), vd.read_write
        ],
        ignores: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
        body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        body: BodyOwners,
        friction: vd.TensorView[REAL, (vd.dyn,), vd.read_write],
    ) -> None:
        tier = self.tier
        w = tier.worlds
        c = tier.colliders
        bound_points(
            state,
            model,
            coupling,
            np.int32(tier.points),
            np.uint32(w),
            grid=_groups(w),
            specializations={REAL: self.real},
        )
        select_colliders(
            rigid,
            library,
            coupling,
            colliders,
            worlds,
            ignores,
            settings,
            np.int32(1),
            np.int32(c.colliders),
            np.int32(c.bodies),
            np.int32(SET_MARGIN),
            np.int32(WORLD_GROUND_FRICTION),
            np.uint32(w),
            grid=_groups(w),
            specializations=self.specializations,
        )
        self.scan(coupling.counts, body_offsets)
        place_members(
            coupling,
            body_offsets,
            body_members,
            np.uint32(w),
            grid=_groups(w),
            specializations=self.specializations,
        )
        slots = tier.slots
        capture_starts(
            rigid,
            coupling,
            np.uint32(slots),
            grid=_groups(slots),
            specializations={REAL: self.real},
        )
        rest_colliders(
            rigid,
            coupling,
            colliders,
            np.uint32(slots),
            grid=_groups(slots),
            specializations={REAL: self.real},
        )
        slot_tables(
            rigid,
            coupling,
            body_offsets,
            body_members,
            body,
            friction,
            np.uint32(w),
            grid=_groups(w),
            specializations=self.slot_specializations,
        )


class CloseContinuum(vd.Module):
    """A coupling interval closes, before the step: each collider's motion over it, each responding body's row
    (a link's too, its articulation's system responding for it), every world's systems and the reactions
    cleared."""

    def __init__(self, real, tier: ContinuumTier) -> None:
        super().__init__()
        self.real = real
        self.tier = tier
        self.specializations = {REAL: real, BODIES: tier.colliders.bodies}

    def forward(
        self,
        rigid: RigidRows,
        coupling: CouplingRows,
        colliders: ColliderRows,
        trees: TreeRows,
        body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read_write],
        system: SystemSolve,
        pool_systems: PoolSystems,
        reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
    ) -> None:
        tier = self.tier
        slots = tier.slots
        frames = tier.frames
        shape_motion(
            rigid,
            coupling,
            colliders,
            np.uint32(slots),
            grid=_groups(slots),
            specializations={REAL: self.real},
        )
        if frames:
            load_bodies(
                rigid,
                coupling,
                body_offsets,
                body_members,
                bodies,
                np.int32(1),
                np.uint32(frames),
                grid=_groups(frames),
                specializations={REAL: self.real},
            )
            world_systems(
                rigid,
                coupling,
                trees,
                bodies,
                system,
                pool_systems,
                np.int32(tier.width),
                np.uint32(tier.worlds),
                grid=_groups(tier.worlds),
                specializations=self.specializations,
            )
        clear_reactions(
            reactions,
            np.uint32(slots),
            grid=_groups(slots, REACTION_LANES),
            specializations={REAL: self.real},
        )


class RespondContinuum(vd.Module):
    """After the step: each free body's pose and velocity (`respond_bodies`); a link's articulation takes what its
    system took on the host."""

    def __init__(self, real, tier: ContinuumTier) -> None:
        super().__init__()
        self.real = real
        self.tier = tier

    def forward(
        self,
        rigid: RigidRows,
        coupling: CouplingRows,
        colliders: ColliderRows,
        reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
        body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    ) -> None:
        frames = self.tier.frames
        if frames:
            respond_bodies(
                rigid,
                coupling,
                colliders,
                reactions,
                bodies,
                body_offsets,
                body_members,
                np.int32(0),
                np.uint32(frames),
                grid=_groups(frames),
                specializations={REAL: self.real},
            )


# ---- the host ---------------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class ContinuumRegion:
    """A region of `material` to fill: a box of half extents `size`, a sphere of radius `size[0]` or a capsule of
    radius `size[0]` and half-length `size[1]` along its z, posed by `position` and the (w, x, y, z) `orientation`,
    its points moving at `velocity`."""

    kind: int
    size: tuple[float, ...]
    material: Material
    position: tuple[float, float, float] = (0.0, 0.0, 0.0)
    orientation: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class RegionLattice:
    """A region's lattice: its cells along each axis and their pitch, a capsule's half-length in half-pitches, a
    round region's squared radius in half-pitches in the device's precision, and the cells inside."""

    cells: tuple[int, int, int]
    pitch: tuple[float, float, float]
    axial: int
    threshold: float
    inside: int


def region_lattice(
    kind: int, size: Sequence[float], step: float, dtype
) -> RegionLattice:
    """The lattice of pitch `step` filling a region of `kind` and `size` (`ContinuumRegion`), as the spawn kernels
    sample it."""
    if kind == REGION_BOX:
        half = np.asarray(size, dtype=np.float64)
        cells = np.maximum(np.round(2.0 * half / step).astype(np.int64), 1)
        pitch = 2.0 * half / cells
        return RegionLattice(
            tuple(int(n) for n in cells),
            tuple(float(p) for p in pitch),
            0,
            0.0,
            int(cells.prod()),
        )
    radius = float(size[0])
    length = float(size[1]) if kind == REGION_CAPSULE else 0.0
    if (
        kind not in (REGION_SPHERE, REGION_CAPSULE)
        or radius <= 0.0
        or length < 0.0
    ):
        raise ValueError(
            f"a region is a box, a sphere or a capsule of positive radius, not kind {kind} of {size}"
        )
    across = max(int(np.floor(2.0 * radius / step)), 1)
    along = max(int(np.floor(2.0 * (length + radius) / step)), 1)
    axial = int(np.round(2.0 * length / step))
    threshold = float(np.asarray((2.0 * radius / step) ** 2, dtype=dtype))
    offsets = [2 * np.arange(n) + 1 - n for n in (across, across, along)]
    dx, dy, dz = np.meshgrid(*offsets, indexing="ij")
    reach = dx**2 + dy**2 + np.maximum(np.abs(dz) - axial, 0) ** 2
    inside = int(np.count_nonzero(reach.astype(np.float64) <= threshold))
    return RegionLattice(
        (across, across, along), (step, step, step), axial, threshold, inside
    )


def _rotation(orientation) -> np.ndarray:
    w, x, y, z = np.asarray(orientation, dtype=np.float64) / np.linalg.norm(
        orientation
    )
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


@dataclass(frozen=True)
class ContinuumBlock:
    """A spawned region: its world, its rows `[first, first + count)` and its material row."""

    world: int
    first: int
    count: int
    material: int
    mass: float

    @property
    def points(self) -> slice:
        return slice(self.first, self.first + self.count)


@dataclass
class _World:
    rows: Ranges
    regions: list[ContinuumBlock | None]


@dataclass(frozen=True)
class LibraryShape:
    """A library entry: its shape row among the rigid rows and its mesh in its frame, empty for a plane."""

    shape: int
    mesh: ColliderMesh


_NUMPY = {vd.f64: np.float64, vd.f32: np.float32}


class ContinuumPool:
    """The pooled granular continua of every world of `tier` and their Programs (module docstring). A world's
    gravity, ground and ground friction are its row (`set_world`), the grid's spacing, its points per spacing and
    its origin the pool's (`set_grid`). `spawn` fills a region of a world, `despawn` empties it. The coupling's
    library (`set_library`), rigid rows (`rigid`) and trees (`trees`) are the host's to write before `open`."""

    def __init__(
        self,
        tier: ContinuumTier,
        real=None,
        options: MixedContinuumOptions | None = None,
        serial: bool | None = None,
    ) -> None:
        real = device_real(real)
        self.tier = tier
        self.real = real
        self.options = MixedContinuumOptions() if options is None else options
        dtype = _NUMPY[real]
        self.dtype = dtype
        t = tier
        w = t.worlds
        n = t.all_points
        cap = t.capacity_blocks
        slots = max(t.slots, 1)
        frames = max(t.frames, 1)
        width = t.width
        triangle = width * (width + 1) // 2

        def reals(shape, fill=0.0) -> vd.storage.TensorStorage:
            return vd.storage.from_numpy(np.full(shape, fill, dtype=dtype))

        def ints(shape, fill=0) -> vd.storage.TensorStorage:
            return vd.storage.from_numpy(np.full(shape, fill, dtype=np.int32))

        def zeros(shape, of=None) -> vd.storage.TensorStorage:
            return vd.storage.zeros(
                dtype=real if of is None else of, shape=shape
            )

        warm = np.zeros((n, CONTACT_SLOTS, WARM_FIELDS), dtype)
        warm[:, :, WARM_COLLIDER] = NO_CONE
        self.state = MixedState(
            x=reals((n, 3)),
            v=reals((n, 3)),
            affine=reals((n, 3, 3)),
            stress=reals((n, 6)),
            warm=vd.storage.from_numpy(warm),
        )
        self.model = ContinuumModel(
            mass=reals((n,)),
            volume=reals((n,)),
            material=ints((n,), -1),
            materials=reals((w * t.regions, MATERIAL_FIELDS)),
        )
        cells = cap * BLOCK_NODES
        cones = CONTACT_SLOTS * n
        self.blocks = GridBlocks(
            order=zeros((n,), vd.u32),
            point_block=ints((n,), -1),
            occupied=zeros((cap,), vd.u32),
            ranges=zeros((cap, 2), vd.u32),
            cells=zeros((cap, BLOCK_NODES + 1), vd.u32),
            active=zeros((cap,), vd.u32),
            sources=zeros((cap, NEIGHBORS), vd.i32),
            targets=zeros((cap, NEIGHBORS), vd.i32),
            counts=zeros((2,), vd.u32),
        )
        self.nodes = Nodes(
            inverse_mass=zeros((cells,)),
            mass=zeros((cells,)),
            u=zeros((cells, 3)),
            free=zeros((cells, 3)),
            before=zeros((cells, 3)),
            corners=zeros((8, cells), vd.i32),
        )
        self.cells = Cells(
            b8=zeros((18, 8 * cells)),
            nodes=zeros((8, cells), vd.i32),
            data=zeros((8, cells)),
            impulse=zeros((6, cells)),
            starts=zeros((COLORS + 1,), vd.i32),
            run=zeros((cells,), vd.i32),
        )
        self.cones = Cones(
            nodes=zeros((8, cones), vd.i32),
            pair=zeros((8, cones)),
            data=zeros((CONE_FIELDS, cones)),
            system=zeros((cones,), vd.i32),
            jacobian=zeros((3 * width, cones)),
            gain=zeros((3 * width, cones)),
            impulse=zeros((3, cones)),
            delta=zeros((3, cones)),
            runs=zeros((cones + 1,), vd.i32),
            group_runs=zeros((COLORS + 1,), vd.i32),
            group_cones=zeros((COLORS + 1,), vd.i32),
        )
        self.motion = Systems(
            qd=zeros((frames, width)), free=zeros((frames, width))
        )
        ring = self.options.anderson + 1
        self.mix = Mix(
            x=zeros((ring, 6 * cells + 3 * cones)),
            g=zeros((ring, 6 * cells + 3 * cones)),
            partials=zeros((DOT_GROUPS, NORMAL_ENTRIES)),
            weights=zeros((ANDERSON_CAP,)),
            history=zeros((max(self.options.iterations, 1),)),
            settings=zeros((SETTINGS,)),
            done=zeros((1,), vd.i32),
        )
        self.contacts = PointContacts(
            records=zeros((n, CONTACT_SLOTS, SLOT_FIELDS)),
            counts=zeros((n,), vd.u32),
            delassus=zeros((n,)),
        )
        self.stats_storage = zeros((STATS,), vd.u32)
        self.settings = reals((MIXED_SETTINGS,))
        self.worlds = reals((w, MIXED_WORLD_FIELDS))

        tables = collider_tables([], [], t.library_capacity)
        self.colliders = ColliderRows(
            vertices=vd.storage.from_numpy(tables["vertices"].astype(dtype)),
            triangles=vd.storage.from_numpy(
                tables["triangles"].astype(np.int32)
            ),
            sides=vd.storage.from_numpy(tables["sides"].astype(dtype)),
            neighbor_offsets=vd.storage.from_numpy(
                tables["neighbor_offsets"].astype(np.int32)
            ),
            neighbors=vd.storage.from_numpy(
                tables["neighbors"].astype(np.int32)
            ),
            bounds=vd.storage.from_numpy(tables["bounds"].astype(dtype)),
            links=vd.storage.from_numpy(tables["links"].astype(np.int32)),
            roots=ints((slots, 2)),
            spans=reals((slots, SPAN_FIELDS)),
            motion=vd.storage.from_numpy(
                np.tile(
                    pose_row(np.zeros(3), (1.0, 0.0, 0.0, 0.0)), (slots, 1)
                ).astype(dtype)
            ),
        )
        self.normals = ColliderNormals(
            edges=reals((tables["triangles"].shape[0], 3, 3)),
            corners=reals((tables["vertices"].shape[0], 3)),
        )
        self.friction = reals((slots,))
        self.reactions = reals((slots, 6))
        self.ignores = ints((slots,))
        self.body_offsets = ints((t.frames + 1,))
        self.body_members = ints((slots,))
        self.bodies = reals((frames, BODY_FIELDS))
        self.body = BodySolve(
            change=zeros((frames, 6)),
            direction=zeros((frames, 6)),
            mapped=zeros((frames, 6)),
            conjugate=zeros((frames, 6)),
            owner=ints((slots,), -1),
            shares=zeros((slots, 6)),
            frame_shares=zeros((frames, SHARE_FIELDS)),
        )
        self.system = SystemSolve(
            dofs=ints((frames,)),
            offsets=ints((frames + 1,)),
            members=ints((frames,)),
            mass=reals((frames, triangle)),
            inverse=reals((frames, triangle)),
            jacobian=reals((frames, 6, width)),
            change=zeros((frames, width)),
            direction=zeros((frames, width)),
            gradient=zeros((frames, width)),
            residual=zeros((frames, width)),
            precond=zeros((frames, width)),
            conjugate=zeros((frames, width)),
            product=zeros((frames, width)),
            hessian=zeros((frames, triangle)),
            sums=zeros((frames, NODE_PARTIALS)),
            taken=zeros((frames, width)),
            moved=zeros((frames, width)),
        )
        self.pool_systems = PoolSystems(
            free=ints((frames,), -1), tree=ints((frames,), -1)
        )
        entries = max(t.entries, 1)
        self.library = LibraryRows(
            shapes=ints((entries,)),
            roots=ints((entries, 2)),
            offsets=ints((w + 2,)),
        )
        self.coupling = CouplingRows(
            settings=reals((COUPLING_SETTINGS,)),
            pins=ints((slots,), -1),
            holders=ints((1,), -1),
            extents=reals((w, EXTENT_FIELDS)),
            slot_shapes=ints((slots,), -1),
            starts=reals((slots, START_FIELDS)),
            body_rows=ints((frames,), -1),
            counts=ints((t.frames + 1,)),
            members=ints((slots,)),
            wrench=reals((frames, 6)),
        )
        self.rigid = RigidRows(
            q=reals((1, 7)),
            v=reals((1, 6)),
            rest=reals((1,)),
            asleep=ints((1,)),
            inertia=reals((1, 10)),
            link=ints((1, 2), -1),
            link_poses=reals((1, 1, 7)),
            shape_body=ints((1,), -1),
            shape_kind=ints((1,)),
            geometry=reals((1, 10)),
            shape_friction=reals((1,)),
        )
        self.trees = TreeRows(
            dofs=ints((1,)),
            mass=reals((1, triangle)),
            inverse=reals((1, triangle)),
            columns=reals((1, width, 6)),
            dof_links=ints((1, width, 2)),
            roots=reals((1, 1, 3)),
        )
        self.staging = RegionStaging(
            counts=ints((STAGE_FIELDS,)), reals=reals((STAGE_REALS,))
        )
        self.clear = ints((CLEAR_FIELDS,))

        self._worlds = [
            _World(Ranges(t.points), [None] * t.regions) for _ in range(w)
        ]
        for world in range(w):
            self.set_world(world)
        self.spacing = 0.03
        self.per_axis = 2
        self.origin = np.zeros(3)
        self.h = 0.0
        if serial is None:
            session = vd.current_session()
            serial = session is not None and session.arch == vd.cpu
        self.step_module = MixedSubstep(
            real,
            t.points,
            cap,
            t.colliders.colliders,
            t.frames,
            t.frames,
            width,
            self.options,
            serial,
            worlds=w,
        )
        self.spawn_module = SpawnRegion(real, tier)
        self.clear_module = ClearRegion(real, tier)
        self.open_module = OpenContinuum(real, tier)
        self.close_module = CloseContinuum(real, tier)
        self.respond_module = RespondContinuum(real, tier)

    # ---- worlds, the grid and the library ------------------------------------------------------------------------

    def set_world(
        self,
        world: int,
        gravity=(0.0, 0.0, -GRAVITY),
        ground: Plane | None = FLAT_GROUND,
        ground_friction: float = 0.5,
    ) -> None:
        """World `world`'s gravity, ground plane (None for none) and its friction. An `open` whose library holds a
        plane sets the ground and its friction."""
        self.worlds[world : world + 1] = world_row(
            gravity, ground, ground_friction
        )[None].astype(self.dtype)

    def set_grid(
        self, spacing: float, per_axis: int = 2, origin=(0.0, 0.0, 0.0)
    ) -> None:
        """The grid's spacing, its points per spacing along each axis for the next spawns, and its origin, a node;
        the grid's keys reach `continuum.AXIS_BITS` blocks of 4 cells along each axis about it."""
        self.spacing = float(spacing)
        self.per_axis = int(per_axis)
        self.origin = np.asarray(origin, dtype=np.float64)
        self.h = 0.0

    def set_library(
        self,
        shared: Sequence[LibraryShape],
        worlds: Sequence[Sequence[LibraryShape]],
    ) -> None:
        """Replaces the collider library: the shapes every world shares, then per world its own, with their
        meshes' pseudonormals."""
        t = self.tier
        if len(worlds) != t.worlds:
            raise ValueError(
                f"the library lists {len(worlds)} worlds of the pool's {t.worlds}"
            )
        if any(len(own) > t.colliders.library for own in [shared, *worlds]):
            raise ValueError(
                f"a world's library holds at most {t.colliders.library} shapes"
            )
        entries = [*shared, *(entry for own in worlds for entry in own)]
        tables = collider_tables(
            [entry.mesh for entry in entries], [], t.library_capacity
        )
        for name in ("vertices", "sides", "bounds"):
            getattr(self.colliders, name)[0 : tables[name].shape[0]] = tables[
                name
            ].astype(self.dtype)
        for name in ("triangles", "neighbor_offsets", "neighbors", "links"):
            getattr(self.colliders, name)[0 : tables[name].shape[0]] = tables[
                name
            ].astype(np.int32)
        edges, corners = pseudo_normals(
            tables["vertices"], tables["triangles"][:, :3]
        )
        self.normals.edges[0 : edges.shape[0]] = edges.astype(self.dtype)
        self.normals.corners[0 : corners.shape[0]] = corners.astype(self.dtype)
        if entries:
            self.library.shapes[0 : len(entries)] = np.array(
                [entry.shape for entry in entries], np.int32
            )
            self.library.roots[0 : len(entries)] = tables["roots"][
                : len(entries)
            ].astype(np.int32)
        counts = [len(shared), *(len(own) for own in worlds)]
        self.library.offsets[0 : t.worlds + 2] = np.cumsum([0, *counts]).astype(
            np.int32
        )

    def set_interval(self, opening: float, closing: float) -> None:
        """The coupling interval that opens and the one that closes (`deformable_coupling.CPL_*`)."""
        row = np.zeros(COUPLING_SETTINGS)
        row[CPL_INTERVAL] = opening
        row[CPL_ELAPSED] = closing
        self.coupling.settings[0:COUPLING_SETTINGS] = row.astype(self.dtype)

    # ---- spawning ------------------------------------------------------------------------------------------------

    def spawn(self, world: int, region: ContinuumRegion) -> ContinuumBlock:
        """Fills `region` of world `world` with points at rest relative to its velocity."""
        t = self.tier
        state = self._worlds[world]
        step = self.spacing / self.per_axis
        lattice = region_lattice(region.kind, region.size, step, self.dtype)
        cells = int(np.prod(lattice.cells))
        if cells > t.lattice:
            raise ValueError(
                f"the region's {cells} lattice cells exceed the tier's {t.lattice}"
            )
        if lattice.inside == 0:
            raise ValueError("the region holds no lattice cell")
        slot = next(
            (k for k, held in enumerate(state.regions) if held is None), None
        )
        if slot is None:
            raise ValueError(f"world {world} holds its {t.regions} regions")
        start = state.rows.take(lattice.inside)
        if start is None:
            raise ValueError(
                f"world {world}'s rows hold no {lattice.inside} points more"
            )
        material = world * t.regions + slot
        volume = float(np.prod(lattice.pitch))
        mass = region.material.density * volume
        block = ContinuumBlock(
            world, world * t.points + start, lattice.inside, material, mass
        )
        state.regions[slot] = block
        counts = np.zeros(STAGE_FIELDS, np.int32)
        counts[STAGE_FIRST] = block.first
        counts[STAGE_COUNT] = block.count
        counts[STAGE_CELLS : STAGE_CELLS + 3] = lattice.cells
        counts[STAGE_KIND] = region.kind
        counts[STAGE_AXIAL] = lattice.axial
        counts[STAGE_MATERIAL] = material
        values = np.zeros(STAGE_REALS)
        values[STAGE_ROTATION : STAGE_ROTATION + 9] = _rotation(
            region.orientation
        ).reshape(-1)
        values[STAGE_TRANSLATION : STAGE_TRANSLATION + 3] = region.position
        values[STAGE_VELOCITY : STAGE_VELOCITY + 3] = region.velocity
        values[STAGE_PITCH : STAGE_PITCH + 3] = lattice.pitch
        values[STAGE_THRESHOLD] = lattice.threshold
        values[STAGE_MASS] = mass
        values[STAGE_VOLUME] = volume
        values[STAGE_ROW : STAGE_ROW + MATERIAL_FIELDS] = region.material.row()
        self.staging.counts[0:STAGE_FIELDS] = counts
        self.staging.reals[0:STAGE_REALS] = values.astype(self.dtype)
        self.spawn_module(*self.spawn_arguments())
        self.h = 0.0
        return block

    def despawn(self, block: ContinuumBlock) -> None:
        """Empties `block`'s rows and gives them and its material row back to its world."""
        state = self._worlds[block.world]
        slot = block.material - block.world * self.tier.regions
        if state.regions[slot] != block:
            raise ValueError("the block is not its world's")
        state.regions[slot] = None
        state.rows.give(
            block.first - block.world * self.tier.points, block.count
        )
        self.clear[0:CLEAR_FIELDS] = np.array(
            [block.first, block.count], np.int32
        )
        self.clear_module(*self.clear_arguments())
        self.h = 0.0

    def blocks_of(self, world: int) -> list[ContinuumBlock]:
        return [
            block for block in self._worlds[world].regions if block is not None
        ]

    # ---- the Programs' arguments ---------------------------------------------------------------------------------

    def spawn_arguments(self) -> tuple:
        return (self.staging, self.state, self.model)

    def clear_arguments(self) -> tuple:
        return (self.clear, self.state, self.model)

    def step_arguments(self) -> tuple:
        """The step's arguments, in `MixedSubstep.forward`'s order."""
        return (
            self.state,
            self.model,
            self.blocks,
            self.nodes,
            self.cells,
            self.cones,
            self.motion,
            self.mix,
            self.colliders,
            self.normals,
            self.friction,
            self.contacts,
            self.settings,
            self.worlds,
            self.stats_storage,
            self.reactions,
            self.body_offsets,
            self.body_members,
            self.bodies,
            self.body,
            self.system,
        )

    def open_arguments(self) -> tuple:
        return (
            self.state,
            self.model,
            self.rigid,
            self.library,
            self.coupling,
            self.colliders,
            self.worlds,
            self.ignores,
            self.settings,
            self.body_offsets,
            self.body_members,
            BodyOwners(owner=self.body.owner),
            self.friction,
        )

    def close_arguments(self) -> tuple:
        return (
            self.rigid,
            self.coupling,
            self.colliders,
            self.trees,
            self.body_offsets,
            self.body_members,
            self.bodies,
            self.system,
            self.pool_systems,
            self.reactions,
        )

    def respond_arguments(self) -> tuple:
        return (
            self.rigid,
            self.coupling,
            self.colliders,
            self.reactions,
            self.body_offsets,
            self.body_members,
            self.bodies,
        )

    # ---- stepping ------------------------------------------------------------------------------------------------

    def write_settings(self, h: float) -> None:
        """The step's settings for a step of `h`: the grid's, and the least node mass a share of the heaviest
        live point's."""
        masses = [
            block.mass
            for state in self._worlds
            for block in state.regions
            if block is not None
        ]
        lightest = LIGHTEST * max(masses, default=0.0)
        settings = mixed_settings(
            self.spacing, self.origin, lightest, (0.0, 0.0, -GRAVITY), h
        )
        self.settings[0:MIXED_SETTINGS] = settings.astype(self.dtype)
        self.h = h

    def open(self, interval: float) -> None:
        """Opens a coupling interval of `interval`, the colliders posed where their bodies are."""
        if self.h == 0.0:
            self.write_settings(interval)
        row = self.coupling.settings.to_numpy()
        row[CPL_INTERVAL] = interval
        self.coupling.settings[0:COUPLING_SETTINGS] = row
        self.open_module(*self.open_arguments())

    def step(self, dt: float) -> None:
        """Closes the open interval after `dt` (the rigid rows where their bodies ended it), steps every world over
        it and responds."""
        if dt != self.h:
            self.write_settings(dt)
        row = self.coupling.settings.to_numpy()
        row[CPL_ELAPSED] = dt
        self.coupling.settings[0:COUPLING_SETTINGS] = row
        self.close_module(*self.close_arguments())
        self.step_module(*self.step_arguments())
        self.respond_module(*self.respond_arguments())

    # ---- reading back --------------------------------------------------------------------------------------------

    def positions(self, block: ContinuumBlock) -> np.ndarray:
        return self.state.x.to_numpy()[block.points].astype(np.float64)

    def velocities(self, block: ContinuumBlock) -> np.ndarray:
        return self.state.v.to_numpy()[block.points].astype(np.float64)

    def collider_reactions(self, world: int) -> np.ndarray:
        """World `world`'s slots' impulses from its points over the last step: the torque about the slot's origin
        where the step ended, then the force."""
        c = self.tier.colliders.colliders
        return self.reactions.to_numpy()[world * c : (world + 1) * c].astype(
            np.float64
        )

    def stats(self) -> dict[str, int]:
        s = self.stats_storage.to_numpy()
        return {
            "blocks": int(s[STAT_BLOCKS]),
            "lost": int(s[STAT_LOST]),
            "contacts": int(s[STAT_CONTACTS]),
            "iterations": int(s[STAT_ITERATIONS]),
        }

    def validate(self) -> None:
        """Each world's blocks hold disjoint rows of its slab that, with its free rows, cover it; each block's rows
        name its material row and every other row none."""
        t = self.tier
        material = self.model.material.to_numpy()
        expected = np.full(t.all_points, -1, np.int32)
        for w, state in enumerate(self._worlds):
            covered = np.zeros(t.points, np.int32)
            for start, size in state.rows.free:
                covered[start : start + size] += 1
            for slot, block in enumerate(state.regions):
                if block is None:
                    continue
                if block.world != w or block.material != w * t.regions + slot:
                    raise AssertionError(
                        f"world {w}'s region {slot} names another world or material row"
                    )
                local = block.first - w * t.points
                covered[local : local + block.count] += 1
                expected[block.points] = block.material
            if np.any(covered != 1):
                raise AssertionError(
                    f"world {w}'s blocks and free rows do not cover its slab once"
                )
        if not np.array_equal(material, expected):
            raise AssertionError("a row's material is not its block's")

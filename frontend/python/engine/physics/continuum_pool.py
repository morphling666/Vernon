"""The pooled granular continua of every world (world.md 5): material points in world-major slabs of a capacity tier
(`ContinuumTier`), stepped together by one Mixed MPM step (`mixed_step.MixedStep`), the spawn kernels that fill a
region with points on the device, and the host's allocator of each world's rows.

A region is a box, a sphere or a capsule (its axis along its frame's z) at a pose. Its points sit on a lattice of
`spacing / per_axis` pitch centered in the region, a box's stretched to fill it exactly; a round region keeps the
lattice cells whose centers lie within it, tested in whole half-pitches against a threshold the host stages in the
device's precision, so the host's count and the device's agree. The host takes the count's rows from the world's
slab and a material row, stages the region, and the spawn Program writes the points; a despawn empties the rows
(material -1), which the grid then skips. Each world steps against its own colliders, gravity and ground (its
row of `worlds`), so a spawn or a despawn changes no other world's points.

A world may hold one robot-local bed: an upright box region whose window follows a body row of the rigid rows (a
robot's trunk), so a robot walks on sand a few thousand points large. As each interval opens `FollowBeds` shifts the
window by one lattice cell along each of its axes where the body lies more than a cell from its center, so it keeps
the lattice the bed spawned on; it decides on the device from the rigid rows, so no host reads the body or the
window, and it runs each interval while some world holds a bed. The points a window leaves behind past
its box empty their rows, and each cell it enters fills, in order, the next of the bed's empty rows with a point at
rest, undeformed, as the spawn placed it; its rows hold `bed_slack` more than its lattice for that. Four
frictionless walls in its world's row (`mixed_step.WORLD_WALLS`) through the window's outer points stand for the
sand beyond them; the bed settles at rest where its bottom points' centers lie on its ground, as points settle with
their centers on a boundary, so it is placed so.

The coupling with the rigid world runs on the device as the deformables' does (`deformable_coupling`): the open
Program selects each world's colliders from the collider library and gives each slot its friction and its frame,
the close Program moves the colliders over the interval, loads the responding bodies' rows and writes every
world's systems, and the respond Program hands each free body its pose and velocity. An articulation's links
respond within the step through its system, whose tables are the rigid step's (`TreeRows`), and the respond Program
adds what each tree's system took to its velocities and configuration.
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
    lower_bound,
    pseudo_normals,
)
from .continuum_cook import Material
from .deformable_contact import (
    BODY_FIELDS,
    NO_COLLIDERS,
    REACTION_LANES,
    SPAN_FIELDS,
    ColliderCapacity,
    ColliderMesh,
    ColliderRows,
    clear_reactions,
    collider_tables,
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
    Respond,
    RigidRows,
    SystemTaken,
    SystemTrees,
    TreeRows,
    assemble_systems,
    body_pose,
    capture_starts,
    empty_rigid,
    empty_trees,
    load_bodies,
    place_members,
    rest_colliders,
    select_colliders,
    shape_friction,
    shape_motion,
)
from .deformable_pool import DeformablePool, Ranges
from .ground import FLAT_GROUND, Plane
from .mixed_device import (
    ANDERSON_CAP,
    COLORS,
    CONE_FIELDS,
    DOT_GROUPS,
    NORMAL_ENTRIES,
    SETTINGS,
    STARTS,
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
    SURFACE_ROW_BITS,
    WARM_COLLIDER,
    WARM_FIELDS,
    WORLD_GROUND_FRICTION,
    WORLD_LIGHTEST,
    WORLD_WALL_AXIS,
    WORLD_WALL_CENTER,
    WORLD_WALL_HALF,
    WORLD_WALLS,
    DeformableSurfaces,
    MixedContinuumOptions,
    MixedState,
    MixedStep,
    mixed_settings,
    no_surfaces,
    solve_rows,
    surface_vertices,
    sweep_grids_storage,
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

# A world's robot-local bed, the box region that follows a body (module docstring), its integers: its rows (0 for no
# bed) and its material row, its lattice's cells along its axes, its window's offset in cells from where it spawned
# and its last shift, each axis at most one cell, the cells its last shift found no free row for, where its free
# rows start in the shift's list of them, and the body row it follows (-1 for none). The host writes its rows,
# material, cells and body; the device its offset, shift, shortfall and free rows.
BED_FIRST = 0
BED_COUNT = 1
BED_MATERIAL = 2
BED_CELLS = 3
BED_OFFSET = 6
BED_SHIFT = 8
BED_SHORT = 10
BED_FREE = 11
BED_FOLLOW = 12
BED_INTS = 13
# Its reals: its axes' (cos, sin) about z, where it spawned, its lattice's pitch along its axes, and each point's mass
# and volume.
BED_AXIS = 0
BED_CENTER = 2
BED_PITCH = 5
BED_MASS = 8
BED_VOLUME = 9
BED_REALS = 10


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
class LocalBeds:
    """Each world's robot-local bed (`BED_*`)."""

    ints: vd.TensorView[vd.i32, (vd.dyn, BED_INTS), vd.read_write]
    reals: vd.TensorView[REAL, (vd.dyn, BED_REALS), vd.read]


@vd.params
class PoolSystems:
    """Per system whether it is a free body's (1, else -1) and the tree row it moves (-1 for none)."""

    free: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    tree: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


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


# ---- robot-local beds -------------------------------------------------------------------------------------------------


@vd.func
def bed_window(beds, w):
    """World `w`'s bed's axes (cos, sin), its window's center and its box's half extents along its axes; its walls
    stand half a pitch inside, through its outer points."""
    r = beds.reals
    c = r[w, BED_AXIS]
    s = r[w, BED_AXIS + 1]
    along = REAL(beds.ints[w, BED_OFFSET]) * r[w, BED_PITCH]
    across = REAL(beds.ints[w, BED_OFFSET + 1]) * r[w, BED_PITCH + 1]
    center = vd.Vector(
        [
            r[w, BED_CENTER] + c * along - s * across,
            r[w, BED_CENTER + 1] + s * along + c * across,
            r[w, BED_CENTER + 2],
        ]
    )
    half_x = REAL(beds.ints[w, BED_CELLS]) * r[w, BED_PITCH] * 0.5
    half_y = REAL(beds.ints[w, BED_CELLS + 1]) * r[w, BED_PITCH + 1] * 0.5
    return c, s, center, half_x, half_y


@vd.func
def bed_entering(beds, w):
    """How many lattice cells world `w`'s bed's last shift brings into its window: a column of cells across the
    leading edge of each axis it shifted along, their shared corner column once."""
    nx = beds.ints[w, BED_CELLS]
    ny = beds.ints[w, BED_CELLS + 1]
    nz = beds.ints[w, BED_CELLS + 2]
    sx = beds.ints[w, BED_SHIFT]
    sy = beds.ints[w, BED_SHIFT + 1]
    along = 0
    if sx != 0:
        along = ny * nz
    across = 0
    if sy != 0:
        across = nx * nz
        if sx != 0:
            across = (nx - 1) * nz
    return along, along + across


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def shift_beds(
    beds: LocalBeds,
    rigid: RigidRows,
    worlds: vd.TensorView[REAL, (vd.dyn, MIXED_WORLD_FIELDS), vd.read_write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Shifts world `w`'s bed's window a cell along each of its axes where its body's origin lies more than a cell
    from its center (module docstring), and stands its world's walls through the window's outer points."""
    w = vd.i32(gid[0])
    if w < vd.i32(count) and beds.ints[w, BED_COUNT] > 0:
        r = beds.reals
        body = beds.ints[w, BED_FOLLOW]
        c, s, center, half_x, half_y = bed_window(beds, w)
        shift_x = 0
        shift_y = 0
        if body >= 0:
            # A link's row holds where it was a substep ago; its pose as the step sensed it is its tree's.
            origin = body_pose(rigid, body)
            dx = origin[4] - center[0]
            dy = origin[5] - center[1]
            along = (c * dx + s * dy) / r[w, BED_PITCH]
            across = (c * dy - s * dx) / r[w, BED_PITCH + 1]
            if along > 1.0:
                shift_x = 1
            elif along < -1.0:
                shift_x = -1
            if across > 1.0:
                shift_y = 1
            elif across < -1.0:
                shift_y = -1
        beds.ints[w, BED_SHIFT] = shift_x
        beds.ints[w, BED_SHIFT + 1] = shift_y
        beds.ints[w, BED_OFFSET] = beds.ints[w, BED_OFFSET] + shift_x
        beds.ints[w, BED_OFFSET + 1] = beds.ints[w, BED_OFFSET + 1] + shift_y
        c, s, center, half_x, half_y = bed_window(beds, w)
        worlds[w, WORLD_WALLS] = REAL(1.0)
        worlds[w, WORLD_WALL_AXIS] = c
        worlds[w, WORLD_WALL_AXIS + 1] = s
        worlds[w, WORLD_WALL_CENTER] = center[0]
        worlds[w, WORLD_WALL_CENTER + 1] = center[1]
        worlds[w, WORLD_WALL_HALF] = half_x - 0.5 * r[w, BED_PITCH]
        worlds[w, WORLD_WALL_HALF + 1] = half_y - 0.5 * r[w, BED_PITCH + 1]


@vd.func
def in_shifted_bed(beds, w, p):
    """Whether row `p` is one of world `w`'s bed's rows and the bed's window shifted."""
    first = beds.ints[w, BED_FIRST]
    shifted = beds.ints[w, BED_SHIFT] != 0 or beds.ints[w, BED_SHIFT + 1] != 0
    return shifted and p >= first and p < first + beds.ints[w, BED_COUNT]


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def bed_leave(
    beds: LocalBeds,
    state: MixedState,
    model: ContinuumModel,
    points: vd.i32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Empties each point of a shifted bed that lies past its window's box, half a pitch past its walls, so a point
    the walls hold is never emptied by rounding."""
    i = gid[0]
    if i < count:
        p = vd.i32(i)
        w = p // points
        if in_shifted_bed(beds, w, p) and model.material[p] >= 0:
            c, s, center, half_x, half_y = bed_window(beds, w)
            d = state.x[p] - center
            along = c * d[0] + s * d[1]
            across = c * d[1] - s * d[0]
            if vd.abs(along) > half_x or vd.abs(across) > half_y:
                for k in vd.static(range(3)):
                    vd.scatter(state.x, (p, k), REAL(0.0))
                    vd.scatter(state.v, (p, k), REAL(0.0))
                vd.scatter(model.mass, p, REAL(0.0))
                vd.scatter(model.volume, p, REAL(0.0))
                vd.scatter(model.material, p, -1)


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def bed_free_flags(
    beds: LocalBeds,
    model: ContinuumModel,
    flags: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    points: vd.i32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Flags each empty row of a shifted bed."""
    i = gid[0]
    if i < count:
        p = vd.i32(i)
        flag = vd.u32(0)
        if in_shifted_bed(beds, p // points, p) and model.material[p] < 0:
            flag = vd.u32(1)
        flags[i] = flag


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def bed_free_rows(
    beds: LocalBeds,
    free: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    free_count: vd.TensorView[vd.u32, (1,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Where world `w`'s bed's free rows start in the ascending list of every shifted bed's, and how many cells
    entering its window find none."""
    w = vd.i32(gid[0])
    if w < vd.i32(count):
        first = beds.ints[w, BED_FIRST]
        start = lower_bound(free, free_count[0], vd.u32(first))
        end = lower_bound(
            free, free_count[0], vd.u32(first + beds.ints[w, BED_COUNT])
        )
        _, entering = bed_entering(beds, w)
        beds.ints[w, BED_FREE] = vd.i32(start)
        beds.ints[w, BED_SHORT] = vd.max(entering - vd.i32(end - start), 0)


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def bed_enter(
    beds: LocalBeds,
    state: MixedState,
    model: ContinuumModel,
    free: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    free_count: vd.TensorView[vd.u32, (1,), vd.read],
    points: vd.i32,
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The `k`-th cell entering a shifted bed's window takes its `k`-th free row: a point at the cell's center at
    rest, undeformed and without warm starts, as its spawn placed the bed's points."""
    i = gid[0]
    if i < capacity and i < free_count[0]:
        p = vd.i32(free[i])
        w = p // points
        k = vd.i32(i) - beds.ints[w, BED_FREE]
        along, entering = bed_entering(beds, w)
        if k < entering:
            nx = beds.ints[w, BED_CELLS]
            ny = beds.ints[w, BED_CELLS + 1]
            nz = beds.ints[w, BED_CELLS + 2]
            sx = beds.ints[w, BED_SHIFT]
            a = 0
            b = 0
            layer = 0
            if k < along:
                a = 0
                if sx > 0:
                    a = nx - 1
                b = k // nz
                layer = k % nz
            else:
                rest = k - along
                a = rest // nz
                if sx < 0:
                    a = a + 1
                b = 0
                if beds.ints[w, BED_SHIFT + 1] > 0:
                    b = ny - 1
                layer = rest % nz
            r = beds.reals
            c, s, center, _, _ = bed_window(beds, w)
            u = REAL(2 * a + 1 - nx) * 0.5 * r[w, BED_PITCH]
            t = REAL(2 * b + 1 - ny) * 0.5 * r[w, BED_PITCH + 1]
            x = vd.Vector(
                [
                    center[0] + c * u - s * t,
                    center[1] + s * u + c * t,
                    center[2]
                    + REAL(2 * layer + 1 - nz) * 0.5 * r[w, BED_PITCH + 2],
                ]
            )
            for j in vd.static(range(3)):
                vd.scatter(state.x, (p, j), x[j])
                vd.scatter(state.v, (p, j), REAL(0.0))
                for col in vd.static(range(3)):
                    vd.scatter(state.affine, (p, j, col), REAL(0.0))
            for j in vd.static(range(6)):
                vd.scatter(state.stress, (p, j), REAL(0.0))
            for slot in vd.static(range(CONTACT_SLOTS)):
                vd.scatter(state.warm, (p, slot, WARM_COLLIDER), REAL(NO_CONE))
                for j in vd.static(range(1, WARM_FIELDS)):
                    vd.scatter(state.warm, (p, slot, j), REAL(0.0))
            vd.scatter(model.mass, p, r[w, BED_MASS])
            vd.scatter(model.volume, p, r[w, BED_VOLUME])
            vd.scatter(model.material, p, beds.ints[w, BED_MATERIAL])


class FollowBeds(vd.Module):
    """Shifts the robot-local beds' windows after their bodies and moves the rows of those that shifted (module
    docstring): the points a window leaves behind empty their rows and the cells it enters fill from its free
    rows."""

    def __init__(self, real, tier: ContinuumTier) -> None:
        super().__init__()
        self.real = real
        self.tier = tier
        self.free_rows = lib.Compact(tier.all_points)

    def forward(
        self,
        beds: LocalBeds,
        rigid: RigidRows,
        worlds: vd.TensorView[
            REAL, (vd.dyn, MIXED_WORLD_FIELDS), vd.read_write
        ],
        state: MixedState,
        model: ContinuumModel,
    ) -> None:
        tier = self.tier
        w = tier.worlds
        n = tier.all_points
        points = np.int32(tier.points)
        shift_beds(
            beds,
            rigid,
            worlds,
            np.uint32(w),
            grid=_groups(w),
            specializations={REAL: self.real},
        )
        bed_leave(
            beds,
            state,
            model,
            points,
            np.uint32(n),
            grid=_groups(n, SPAWN_LANES),
            specializations={REAL: self.real},
        )
        flags = vd.storage.empty(dtype=vd.u32, shape=(n,))
        free = vd.storage.empty(dtype=vd.u32, shape=(n,))
        bed_free_flags(
            beds,
            model,
            flags,
            points,
            np.uint32(n),
            grid=_groups(n, SPAWN_LANES),
            specializations={REAL: self.real},
        )
        free_count = self.free_rows(flags, free)
        bed_free_rows(
            beds,
            free,
            free_count,
            np.uint32(w),
            grid=_groups(w),
            specializations={REAL: self.real},
        )
        bed_enter(
            beds,
            state,
            model,
            free,
            free_count,
            points,
            np.uint32(n),
            grid=_groups(n, SPAWN_LANES),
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
                coefficient = shape_friction(rigid, row)
            vd.scatter(friction, c, coefficient)
            vd.scatter(body.owner, c, -1)
        for g in range(BODIES):
            y = w * BODIES + g
            for at in range(body_offsets[y], body_offsets[y + 1]):
                vd.scatter(body.owner, body_members[at], y)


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
    """World `w`'s systems (`deformable_coupling.assemble_systems`)."""
    w = vd.i32(gid[0])
    if w < vd.i32(count):
        assemble_systems(
            rigid,
            coupling,
            trees,
            bodies,
            system,
            pool_systems.free,
            pool_systems.tree,
            width,
            w,
        )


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
    """After the step: each world's points' extent where they ended (`bound_points`), which the next opening bounds
    its library by, each free body's pose and velocity and what each articulation's system took
    (`deformable_coupling.Respond`)."""

    def __init__(self, real, tier: ContinuumTier) -> None:
        super().__init__()
        self.real = real
        self.tier = tier
        self.respond = Respond(real, tier.frames)

    def forward(
        self,
        state: MixedState,
        model: ContinuumModel,
        rigid: RigidRows,
        coupling: CouplingRows,
        colliders: ColliderRows,
        trees: TreeRows,
        body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
        system: SystemTaken,
        pool_systems: SystemTrees,
    ) -> None:
        w = self.tier.worlds
        bound_points(
            state,
            model,
            coupling,
            np.int32(self.tier.points),
            np.uint32(w),
            grid=_groups(w),
            specializations={REAL: self.real},
        )
        self.respond(
            rigid,
            coupling,
            colliders,
            trees,
            body_offsets,
            body_members,
            bodies,
            system,
            pool_systems,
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


def bed_slack(cells: Sequence[int]) -> int:
    """The rows a robot-local bed of lattice `cells` holds beyond its points: twice the cells across both its
    leading edges, so a diagonal shift finds rows, and so do the cells sand pushed ahead of the robot keeps from
    leaving behind it."""
    nx, ny, nz = (int(n) for n in cells)
    return 2 * (nx + ny) * nz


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
    bed: ContinuumBlock | None = None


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
    library (`set_library`) is the host's to write before `open`; its rigid rows (`rigid`) and trees (`trees`) are
    the rigid step's storages, set in their place."""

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
            vertex=zeros((3, cones), vd.i32),
            weight=zeros((3, cones)),
            impulse=zeros((3, cones)),
            delta=zeros((3, cones)),
            runs=zeros((cones + 1,), vd.i32),
            group_runs=zeros((COLORS + 1,), vd.i32),
            group_cones=zeros((COLORS + 1,), vd.i32),
        )
        self.vertices = surface_vertices(real, cones)
        self.surfaces = no_surfaces(real)
        self.motion = Systems(
            qd=zeros((frames, width)), free=zeros((frames, width))
        )
        ring = self.options.anderson + 1
        self.mix = Mix(
            x=zeros((ring, 6 * cells + 3 * cones)),
            g=zeros((ring, 6 * cells + 3 * cones)),
            partials=zeros((w * DOT_GROUPS, NORMAL_ENTRIES)),
            weights=zeros((w * ANDERSON_CAP,)),
            history=zeros((max(self.options.iterations, 1), w)),
            settings=zeros((SETTINGS,)),
            cell_world=zeros((cells,), vd.i32),
            cone_world=zeros((cones,), vd.i32),
            node_world=zeros((cells,), vd.i32),
            starts=zeros((w + 1, STARTS), vd.i32),
            running=zeros((w,), vd.i32),
            sweeps=zeros((w,), vd.i32),
            done=zeros((1,), vd.i32),
        )
        self.rows = solve_rows(cells, cones)
        self.grids = sweep_grids_storage()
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
        )
        self.rigid = empty_rigid(real)
        self.trees = empty_trees(real)
        self.staging = RegionStaging(
            counts=ints((STAGE_FIELDS,)), reals=reals((STAGE_REALS,))
        )
        self.clear = ints((CLEAR_FIELDS,))
        self.beds = LocalBeds(
            ints=ints((w, BED_INTS)), reals=reals((w, BED_REALS))
        )
        # The beds' rows as the host wrote them; the device owns their windows' offsets and shifts, their free rows
        # and their shortfalls.
        self._bed_ints = np.zeros((w, BED_INTS), np.int32)
        self._bed_reals = np.zeros((w, BED_REALS))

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
        self.step_module = MixedStep(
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
        self.follow_module = FollowBeds(real, tier)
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
            gravity, ground, ground_friction, 0.0
        )[None].astype(self.dtype)

    def _heaviest(self, world: int) -> float:
        """The heaviest point's mass among world `world`'s regions."""
        return max(
            (
                block.mass
                for block in self._worlds[world].regions
                if block is not None
            ),
            default=0.0,
        )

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

    def couple_deformables(self, pool: DeformablePool | None) -> None:
        """Meets the surfaces of `pool`'s deformables (None for none) in each step (architecture.md 7.4): its
        storages in their place, a world meeting the pool's world of its index, if the pool holds one. The
        deformables open their surfaces over the pool's step
        (`DeformablePool.open_surfaces`) before it and step over it after it, holding its response as a push."""
        if pool is None:
            self.surfaces = no_surfaces(self.real)
            return
        if pool.tier.worlds * pool.tier.particles >= 1 << SURFACE_ROW_BITS:
            raise ValueError(
                f"the deformables' particle rows exceed the {SURFACE_ROW_BITS} bits the step sorts them by"
            )
        if pool.real is not self.real:
            raise ValueError("the deformables' precision is not the continua's")
        self.surfaces = DeformableSurfaces(
            start=pool.opening.x,
            end=pool.opening.end,
            bounds=pool.opening.bounds,
            layout=pool.opening.layout,
            pushed=pool.state.pushed,
            inverse_mass=pool.model.inverse_mass,
            pinned=pool.model.pinned,
            vertices=pool.elements.vertices,
            faces=pool.surface.faces,
            trees=pool.surface.trees,
            links=pool.surface.links,
            settings=pool.settings,
        )

    # ---- spawning ------------------------------------------------------------------------------------------------

    def spawn(
        self, world: int, region: ContinuumRegion, follows: bool = False
    ) -> ContinuumBlock:
        """Fills `region` of world `world` with points at rest relative to its velocity. A region that `follows` is
        the world's robot-local bed (module docstring): a box upright on its frame's z, at most one per world,
        whose rows hold `bed_slack` more for the cells its window enters."""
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
        rotation = _rotation(region.orientation)
        rows = lattice.inside
        if follows:
            if region.kind != REGION_BOX:
                raise ValueError("a robot-local bed is a box")
            if not np.allclose(rotation[:, 2], (0.0, 0.0, 1.0), atol=1e-9):
                raise ValueError("a robot-local bed stands upright on its z")
            if state.bed is not None:
                raise ValueError(f"world {world} holds a robot-local bed")
            rows += bed_slack(lattice.cells)
        slot = next(
            (k for k, held in enumerate(state.regions) if held is None), None
        )
        if slot is None:
            raise ValueError(f"world {world} holds its {t.regions} regions")
        start = state.rows.take(rows)
        if start is None:
            raise ValueError(f"world {world}'s rows hold no {rows} points more")
        material = world * t.regions + slot
        volume = float(np.prod(lattice.pitch))
        mass = region.material.density * volume
        block = ContinuumBlock(
            world, world * t.points + start, rows, material, mass
        )
        state.regions[slot] = block
        if follows:
            state.bed = block
            bed_ints = self._bed_ints[world]
            bed_ints[:] = 0
            bed_ints[BED_FOLLOW] = -1
            bed_ints[BED_FIRST] = block.first
            bed_ints[BED_COUNT] = block.count
            bed_ints[BED_MATERIAL] = material
            bed_ints[BED_CELLS : BED_CELLS + 3] = lattice.cells
            bed_reals = self._bed_reals[world]
            bed_reals[:] = 0.0
            bed_reals[BED_AXIS : BED_AXIS + 2] = rotation[0:2, 0]
            bed_reals[BED_CENTER : BED_CENTER + 3] = region.position
            bed_reals[BED_PITCH : BED_PITCH + 3] = lattice.pitch
            bed_reals[BED_MASS] = mass
            bed_reals[BED_VOLUME] = volume
            self.beds.ints[world : world + 1] = bed_ints[None]
            self.beds.reals[world : world + 1] = bed_reals[None].astype(
                self.dtype
            )
        counts = np.zeros(STAGE_FIELDS, np.int32)
        counts[STAGE_FIRST] = block.first
        counts[STAGE_COUNT] = lattice.inside
        counts[STAGE_CELLS : STAGE_CELLS + 3] = lattice.cells
        counts[STAGE_KIND] = region.kind
        counts[STAGE_AXIAL] = lattice.axial
        counts[STAGE_MATERIAL] = material
        values = np.zeros(STAGE_REALS)
        values[STAGE_ROTATION : STAGE_ROTATION + 9] = rotation.reshape(-1)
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
        if state.bed == block:
            state.bed = None
            self._bed_ints[block.world] = 0
            self._bed_reals[block.world] = 0.0
            self.beds.ints[block.world : block.world + 1] = self._bed_ints[
                block.world : block.world + 1
            ]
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

    def follow(self, world: int, body: int) -> None:
        """World `world`'s bed follows body row `body` of the rigid rows (-1 stays where it is)."""
        if self._worlds[world].bed is None:
            raise ValueError(f"world {world} holds no robot-local bed")
        if body < -1:
            raise ValueError(f"a bed follows a body row or none, not {body}")
        self._bed_ints[world, BED_FOLLOW] = body
        row = self.beds.ints.to_numpy()[world : world + 1]
        row[0, BED_FOLLOW] = body
        self.beds.ints[world : world + 1] = row

    def bed(self, world: int) -> dict[str, tuple[int, ...] | int]:
        """World `world`'s bed's window offset and last shift in cells, and the cells its last shift found no row
        for."""
        row = self.beds.ints.to_numpy()[world]
        return {
            "offset": tuple(int(v) for v in row[BED_OFFSET : BED_OFFSET + 2]),
            "shift": tuple(int(v) for v in row[BED_SHIFT : BED_SHIFT + 2]),
            "short": int(row[BED_SHORT]),
        }

    # ---- the Programs' arguments ---------------------------------------------------------------------------------

    def spawn_arguments(self) -> tuple:
        return (self.staging, self.state, self.model)

    def clear_arguments(self) -> tuple:
        return (self.clear, self.state, self.model)

    def follow_arguments(self) -> tuple:
        return (self.beds, self.rigid, self.worlds, self.state, self.model)

    def step_arguments(self) -> tuple:
        """The step's arguments, in `STEP_NAMES` order (`MixedStep` takes each Program's from them)."""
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
            self.rows,
            self.grids,
            self.vertices,
            self.surfaces,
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
            self.state,
            self.model,
            self.rigid,
            self.coupling,
            self.colliders,
            self.trees,
            self.body_offsets,
            self.body_members,
            self.bodies,
            SystemTaken(taken=self.system.taken, moved=self.system.moved),
            SystemTrees(tree=self.pool_systems.tree),
        )

    # ---- stepping ------------------------------------------------------------------------------------------------

    def write_settings(self, h: float) -> None:
        """The step's settings for a step of `h`, the grid's."""
        settings = mixed_settings(
            self.spacing, self.origin, (0.0, 0.0, -GRAVITY), h
        )
        self.settings[0:MIXED_SETTINGS] = settings.astype(self.dtype)
        self.h = h

    def open(self, interval: float) -> None:
        """Opens a coupling interval of `interval`, the colliders posed where their bodies are, each world's least
        node mass a share of its heaviest live point's."""
        if self.h == 0.0:
            self.write_settings(interval)
        rows = self.worlds.to_numpy()
        rows[:, WORLD_LIGHTEST] = [
            LIGHTEST * self._heaviest(w) for w in range(len(self._worlds))
        ]
        # A bed's walls follow its window, which `FollowBeds` shifts and stands them by.
        rows[:, WORLD_WALLS] = 0.0
        self.worlds[0 : len(rows)] = rows
        row = self.coupling.settings.to_numpy()
        row[CPL_INTERVAL] = interval
        self.coupling.settings[0:COUPLING_SETTINGS] = row
        if any(state.bed is not None for state in self._worlds):
            self.follow_module(*self.follow_arguments())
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

    def _live(self, block: ContinuumBlock) -> np.ndarray:
        return self.model.material.to_numpy()[block.points] >= 0

    def positions(self, block: ContinuumBlock) -> np.ndarray:
        """`block`'s points' positions; a bed's empty rows hold none."""
        x = self.state.x.to_numpy()[block.points]
        return x[self._live(block)].astype(np.float64)

    def velocities(self, block: ContinuumBlock) -> np.ndarray:
        v = self.state.v.to_numpy()[block.points]
        return v[self._live(block)].astype(np.float64)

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
        name its material row, a bed's rows its material row or none, and every other row none; the device's bed
        rows hold the beds the host spawned and the bodies they follow."""
        t = self.tier
        material = self.model.material.to_numpy()
        expected = np.full(t.all_points, -1, np.int32)
        beds = self.beds.ints.to_numpy()
        for w, state in enumerate(self._worlds):
            if state.bed is not None:
                rows = state.bed.points
                material[rows] = np.where(
                    material[rows] < 0, state.bed.material, material[rows]
                )
            held = self._bed_ints[w]
            if (
                (state.bed is None) != (held[BED_COUNT] == 0)
                or (
                    state.bed is not None
                    and (
                        held[BED_FIRST] != state.bed.first
                        or held[BED_COUNT] != state.bed.count
                    )
                )
                or not np.array_equal(beds[w, :BED_OFFSET], held[:BED_OFFSET])
                or beds[w, BED_FOLLOW] != held[BED_FOLLOW]
            ):
                raise AssertionError(f"world {w}'s bed row is not its bed's")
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

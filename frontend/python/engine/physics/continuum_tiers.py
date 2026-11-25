"""The engine's pooled continua (world.md 5): per capacity tier of `assets/builtin/physics/continuum_tiers.json` the
Programs of a `continuum_pool.ContinuumPool` and the world file of its empty pool, under builtin/physics/continuum.

A tier's Programs share the pool's storages, which the world file lists by their dotted leaf names: the step over
every world (`mixed_step.MixedStep`) as `step` (its opening), `sweeps` (a chunk of its sweeps) and `results`,
`spawn` (`SpawnRegion`), `clear` (`ClearRegion`), `follow` (`FollowBeds`, moving the rows of the robot-local beds
whose windows the host shifted) and the
coupling's `open`, `close` and `respond` (`OpenContinuum`, `CloseContinuum`, `RespondContinuum`). The C++ physics
System takes the smallest tier that holds
every world's points, stages each region as the pool's host does (`ContinuumPool.spawn`) from the fields the layout
names, writes the collider library with its pseudonormals, the rigid rows, the trees' tables and the world rows,
and runs a coupling interval's Programs around the step, `sweeps` the layout's `options.chunks` times; the tier's
options are cooked in, and the System writes the grid's spacing and origin, the least node mass and the step into
the settings row. `f64` tiers cook for the CPU, `f32` ones for the GPUs.
"""

from __future__ import annotations

import argparse
import inspect
import json
import sys
from dataclasses import dataclass
from pathlib import Path

import vernon_dsl as vd

from engine.physics.continuum import (
    MAT_A,
    MAT_KIND,
    MAT_LAMBDA,
    MAT_MU,
    MATERIAL_FIELDS,
    SAND,
    SET_GRAVITY,
    SET_MARGIN,
    SET_ORIGIN,
    SET_SPACING,
    SET_STEP,
    STAT_BLOCKS,
    STAT_CONTACTS,
    STAT_ITERATIONS,
    STAT_LOST,
    STATS,
)
from engine.physics.continuum_pool import (
    BED_AXIS,
    BED_CELLS,
    BED_CENTER,
    BED_COUNT,
    BED_FIRST,
    BED_FOLLOW,
    BED_INTS,
    BED_MASS,
    BED_MATERIAL,
    BED_OFFSET,
    BED_PITCH,
    BED_REALS,
    BED_SHIFT,
    BED_SHORT,
    BED_VOLUME,
    CLEAR_COUNT,
    CLEAR_FIELDS,
    CLEAR_FIRST,
    REGION_BOX,
    REGION_CAPSULE,
    REGION_SPHERE,
    STAGE_AXIAL,
    STAGE_CELLS,
    STAGE_COUNT,
    STAGE_FIELDS,
    STAGE_FIRST,
    STAGE_KIND,
    STAGE_MASS,
    STAGE_MATERIAL,
    STAGE_PITCH,
    STAGE_REALS,
    STAGE_ROTATION,
    STAGE_ROW,
    STAGE_THRESHOLD,
    STAGE_TRANSLATION,
    STAGE_VELOCITY,
    STAGE_VOLUME,
    ClearRegion,
    CloseContinuum,
    ContinuumPool,
    ContinuumTier,
    FollowBeds,
    OpenContinuum,
    RespondContinuum,
    SpawnRegion,
)
from engine.physics.deformable_contact import (
    BODY_CENTER,
    BODY_FIELDS,
    BODY_INVERSE_INERTIA,
    BODY_INVERSE_MASS,
    BODY_LINEAR,
    BODY_PUSHED,
    BODY_TURNED,
    POSE_ANGULAR,
    POSE_FIELDS,
    POSE_LINEAR,
    POSE_POSITION,
    POSE_ROTATION,
    TRI_CORNERS,
    TRI_EDGE_OWNED,
    TRI_FIELDS,
    TRI_VERTEX_OWNED,
    ColliderCapacity,
)
from engine.physics.deformable_coupling import (
    COUPLING_SETTINGS,
    CPL_ELAPSED,
    CPL_INTERVAL,
    EXTENT_FIELDS,
    EXTENT_HIGH,
    EXTENT_LOW,
    EXTENT_SPEED,
    START_FIELDS,
)
from engine.physics.mixed_mpm import LIGHTEST
from engine.physics.mixed_step import (
    MIXED_SETTINGS,
    MIXED_WORLD_FIELDS,
    SURFACE_ROW_BITS,
    WORLD_GROUND_FRICTION,
    WORLD_LIGHTEST,
    WORLD_WALL_AXIS,
    WORLD_WALL_CENTER,
    WORLD_WALL_HALF,
    WORLD_WALLS,
    MixedContinuumOptions,
    MixedResults,
    MixedStep,
    MixedSubstep,
    MixedSweeps,
)
from engine.physics.particles import (
    WORLD_CONTACT,
    WORLD_GRAVITY,
    WORLD_PLANE_NORMAL,
    WORLD_PLANE_OFFSET,
)
from engine.physics.world_file import write_storages

TIER_FILE = (
    Path(__file__).resolve().parents[4]
    / "assets"
    / "builtin"
    / "physics"
    / "continuum_tiers.json"
)
_REALS = {vd.f64: "f64", vd.f32: "f32"}
PROGRAMS = (
    "step",
    "sweeps",
    "results",
    "spawn",
    "clear",
    "follow",
    "open",
    "close",
    "respond",
)
# The interval the world file's settings are written for; the System rewrites the step for another.
COOKED_STEP = 0.005
# The grid the world file's settings are written for; the System writes the scene's.
COOKED_SPACING = 0.03


@dataclass(frozen=True)
class Tiers:
    """The tier file: the cooked solver `options` and the `tiers`."""

    options: MixedContinuumOptions
    tiers: tuple[ContinuumTier, ...]


def load_tiers(path: Path = TIER_FILE) -> Tiers:
    document = json.loads(path.read_text())
    options = MixedContinuumOptions(**document["options"])
    tiers = []
    for entry in document["tiers"]:
        fields = dict(entry)
        fields["colliders"] = ColliderCapacity(**entry["colliders"])
        tiers.append(ContinuumTier(**fields))
    return Tiers(options, tuple(tiers))


TIERS = load_tiers()


def asset_name(index: int, real, program: str) -> str:
    return f"tier{index}_{program}_{_REALS[real]}"


def program_id(index: int, real, program: str) -> str:
    return f"physics/continuum/{asset_name(index, real, program)}"


def world_name(index: int, real) -> str:
    return f"tier{index}_{_REALS[real]}"


def mixed_step(index: int, real) -> MixedStep:
    tier = TIERS.tiers[index]
    return MixedStep(
        real,
        tier.points,
        tier.capacity_blocks,
        tier.colliders.colliders,
        tier.frames,
        tier.frames,
        tier.width,
        TIERS.options,
        serial=real == vd.f64,
        worlds=tier.worlds,
    )


def module(index: int, real, program: str) -> vd.Module:
    tier = TIERS.tiers[index]
    if program == "step":
        return mixed_step(index, real).opening
    if program == "sweeps":
        return mixed_step(index, real).sweeps
    if program == "results":
        return mixed_step(index, real).results
    if program == "spawn":
        return SpawnRegion(real, tier)
    if program == "clear":
        return ClearRegion(real, tier)
    if program == "follow":
        return FollowBeds(real, tier)
    if program == "open":
        return OpenContinuum(real, tier)
    if program == "close":
        return CloseContinuum(real, tier)
    return RespondContinuum(real, tier)


def _named(forward, arguments: tuple) -> dict[str, vd.storage.TensorStorage]:
    names = list(inspect.signature(forward).parameters)[1:]
    named = {}
    for name, value in zip(names, arguments, strict=True):
        if isinstance(value, vd.storage.TensorStorage):
            named[name] = value
        else:
            named.update(
                {
                    f"{name}.{field}": storage
                    for field, storage in vars(value).items()
                }
            )
    return named


def storages(pool: ContinuumPool) -> dict[str, vd.storage.TensorStorage]:
    """Every storage of the tier's Programs by leaf name; a name the Programs share is one storage."""
    named: dict[str, vd.storage.TensorStorage] = {}
    step = pool.step_arguments()
    for forward, arguments in (
        (MixedSubstep.forward, MixedStep.opening_arguments(step)),
        (MixedSweeps.forward, MixedStep.sweeps_arguments(step)),
        (MixedResults.forward, MixedStep.results_arguments(step)),
        (SpawnRegion.forward, pool.spawn_arguments()),
        (ClearRegion.forward, pool.clear_arguments()),
        (FollowBeds.forward, pool.follow_arguments()),
        (OpenContinuum.forward, pool.open_arguments()),
        (CloseContinuum.forward, pool.close_arguments()),
        (RespondContinuum.forward, pool.respond_arguments()),
    ):
        for name, storage in _named(forward, arguments).items():
            if named.setdefault(name, storage) is not storage:
                raise ValueError(
                    f"the tier's Programs name two storages {name}"
                )
    return named


def layout(tier: ContinuumTier) -> dict:
    """What the System reads off the world file: the tier's capacities and the fields of the rows it stages and
    writes."""
    c = tier.colliders
    return {
        "tier": {
            "worlds": tier.worlds,
            "points": tier.points,
            "blocks": tier.blocks,
            "regions": tier.regions,
            "lattice": tier.lattice,
            "width": tier.width,
        },
        "colliders": {
            "colliders": c.colliders,
            "vertices": c.vertices,
            "triangles": c.triangles,
            "bodies": c.bodies,
            "dofs": c.dofs,
            "library": c.library,
        },
        "options": {
            "iterations": TIERS.options.iterations,
            "anderson": TIERS.options.anderson,
            "tolerance": TIERS.options.tolerance,
            "least_iterations": TIERS.options.least_iterations,
            "chunks": -(-TIERS.options.iterations // TIERS.options.chunk),
        },
        "lightest": LIGHTEST,
        "surface_row_bits": SURFACE_ROW_BITS,
        "coupling": dict(
            fields=COUPLING_SETTINGS,
            interval=CPL_INTERVAL,
            elapsed=CPL_ELAPSED,
            start_fields=START_FIELDS,
            extent_fields=EXTENT_FIELDS,
            extent_low=EXTENT_LOW,
            extent_high=EXTENT_HIGH,
            extent_speed=EXTENT_SPEED,
        ),
        "regions": dict(
            box=REGION_BOX, sphere=REGION_SPHERE, capsule=REGION_CAPSULE
        ),
        "stage": dict(
            fields=STAGE_FIELDS,
            first=STAGE_FIRST,
            count=STAGE_COUNT,
            cells=STAGE_CELLS,
            kind=STAGE_KIND,
            axial=STAGE_AXIAL,
            material=STAGE_MATERIAL,
            reals=STAGE_REALS,
            rotation=STAGE_ROTATION,
            translation=STAGE_TRANSLATION,
            velocity=STAGE_VELOCITY,
            pitch=STAGE_PITCH,
            threshold=STAGE_THRESHOLD,
            mass=STAGE_MASS,
            volume=STAGE_VOLUME,
            row=STAGE_ROW,
        ),
        "clear": dict(
            fields=CLEAR_FIELDS, first=CLEAR_FIRST, count=CLEAR_COUNT
        ),
        "bed": dict(
            ints=BED_INTS,
            first=BED_FIRST,
            count=BED_COUNT,
            material=BED_MATERIAL,
            cells=BED_CELLS,
            offset=BED_OFFSET,
            shift=BED_SHIFT,
            short=BED_SHORT,
            follow=BED_FOLLOW,
            reals=BED_REALS,
            axis=BED_AXIS,
            center=BED_CENTER,
            pitch=BED_PITCH,
            mass=BED_MASS,
            volume=BED_VOLUME,
        ),
        "material": dict(
            fields=MATERIAL_FIELDS,
            kind=MAT_KIND,
            mu=MAT_MU,
            lam=MAT_LAMBDA,
            a=MAT_A,
            sand=SAND,
        ),
        "settings": dict(
            fields=MIXED_SETTINGS,
            step=SET_STEP,
            gravity=SET_GRAVITY,
            spacing=SET_SPACING,
            origin=SET_ORIGIN,
            margin=SET_MARGIN,
        ),
        "world": dict(
            fields=MIXED_WORLD_FIELDS,
            gravity=WORLD_GRAVITY,
            plane_normal=WORLD_PLANE_NORMAL,
            plane_offset=WORLD_PLANE_OFFSET,
            contact=WORLD_CONTACT,
            ground_friction=WORLD_GROUND_FRICTION,
            lightest=WORLD_LIGHTEST,
            walls=WORLD_WALLS,
            wall_axis=WORLD_WALL_AXIS,
            wall_center=WORLD_WALL_CENTER,
            wall_half=WORLD_WALL_HALF,
        ),
        "stats": dict(
            fields=STATS,
            blocks=STAT_BLOCKS,
            lost=STAT_LOST,
            iterations=STAT_ITERATIONS,
            contacts=STAT_CONTACTS,
        ),
        "triangle": dict(
            fields=TRI_FIELDS,
            corners=TRI_CORNERS,
            edge_owned=TRI_EDGE_OWNED,
            vertex_owned=TRI_VERTEX_OWNED,
        ),
        "pose": dict(
            fields=POSE_FIELDS,
            rotation=POSE_ROTATION,
            position=POSE_POSITION,
            linear=POSE_LINEAR,
            angular=POSE_ANGULAR,
        ),
        "body": dict(
            fields=BODY_FIELDS,
            inverse_mass=BODY_INVERSE_MASS,
            inverse_inertia=BODY_INVERSE_INERTIA,
            center=BODY_CENTER,
            linear=BODY_LINEAR,
            turned=BODY_TURNED,
            pushed=BODY_PUSHED,
        ),
    }


def write_world(index: int, real, directory: Path) -> Path:
    """The world file of tier `index`'s empty pool: no world has gravity, ground, colliders or points."""
    tier = TIERS.tiers[index]
    pool = ContinuumPool(tier, real, TIERS.options, serial=real == vd.f64)
    for world in range(tier.worlds):
        pool.set_world(world, (0.0, 0.0, 0.0), None, 0.0)
    pool.set_grid(COOKED_SPACING)
    pool.write_settings(COOKED_STEP)
    header = {
        "programs": [
            {"name": p, "id": program_id(index, real, p)} for p in PROGRAMS
        ],
        "worlds": tier.worlds,
        "dt": COOKED_STEP,
        "substeps": 1,
        "real": _REALS[real],
        "links": [],
        "layout": layout(tier),
    }
    return write_storages(
        header, storages(pool), world_name(index, real), directory
    )


for _index in range(len(TIERS.tiers)):
    for _real in _REALS:
        for _program in PROGRAMS:
            globals()[asset_name(_index, _real, _program)] = vd.program_asset(
                id=program_id(_index, _real, _program),
                program=module(_index, _real, _program),
            )


def _main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m engine.physics.continuum_tiers",
        description=__doc__.split("\n")[0],
    )
    worlds = {
        world_name(index, real): (index, real)
        for index in range(len(TIERS.tiers))
        for real in _REALS
    }
    parser.add_argument(
        "world", choices=sorted(worlds), help="the tier's world file"
    )
    parser.add_argument("-o", "--output", type=Path, required=True)
    arguments = parser.parse_args(argv)
    vd.init(arch=vd.cpu)
    index, real = worlds[arguments.world]
    print(write_world(index, real, arguments.output))
    return 0


if __name__ == "__main__":
    sys.exit(_main(sys.argv[1:]))

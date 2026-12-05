"""The engine's pooled deformables (world.md 5): per capacity tier of `assets/builtin/physics/deformable_tiers.json`
the Programs of a `deformable_pool.DeformablePool` and the world file of its empty pool, under
builtin/physics/deformables.

A tier's Programs share the pool's storages, which the world file lists by their dotted leaf names: `substep`
(`vbd.VbdSubstep`, with reactions), `spawn` (`SpawnDeformable`), `clear` (`ClearDeformable`), `reactions`
(`ClearReactions`) and the coupling's `open`, `surfaces`, `close` and `respond` (`deformable_coupling`).
The C++ physics System takes the smallest tier that holds every world's deformables, stages each spawn as the pool's host does
(`DeformablePool._stage`) from the fields the layout names, writes the collider library, the pins and holders and
the world rows, and runs a coupling interval's Programs around the substeps; the tier's options and `iterations`
are cooked in, and the System writes only the substep's and the interval's lengths into the settings rows. `f64`
tiers cook for the CPU, `f32` ones for the GPUs.
"""

from __future__ import annotations

import argparse
import inspect
import json
import sys
from dataclasses import dataclass, replace
from pathlib import Path

import vernon_dsl as vd

from engine.physics.deformable_contact import (
    ATTACH_FIELDS,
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
    CloseColliders,
    OpenColliders,
    OpenSurfaces,
    RespondColliders,
)
from engine.physics.deformable_pool import (
    CLEAR_ATTACHMENTS,
    CLEAR_EDGES,
    CLEAR_FACES,
    CLEAR_FIELDS,
    CLEAR_NODES,
    CLEAR_PARTICLES,
    CLEAR_ROWS,
    HOLD_NONE,
    HOLD_WORLD,
    MAT_DAMPING,
    MAT_DENSITY,
    MAT_POISSON,
    MAT_RADIUS,
    MAT_ROD_BENDING,
    MAT_SHELL_BENDING,
    MAT_THICKNESS,
    MAT_YOUNG,
    MATERIAL_FIELDS,
    MAX_BLOCKS,
    NODE_ESCAPE,
    NODE_FACE,
    NODE_FIELDS,
    NODE_HEIGHT,
    SOFT_COLLIDER,
    SOFT_FIELDS,
    SOFT_ROW,
    SOFT_VERTEX,
    STAGE_BLOCK,
    STAGE_DRAG,
    STAGE_EDGE_BASE,
    STAGE_EDGES,
    STAGE_ENTRY_BASE,
    STAGE_ENTRY_STARTS,
    STAGE_FACE_BASE,
    STAGE_FACES,
    STAGE_FIELDS,
    STAGE_MASS,
    STAGE_MATERIAL,
    STAGE_NEIGHBOR_BASE,
    STAGE_NEIGHBORS,
    STAGE_NODE_BASE,
    STAGE_NODES,
    STAGE_PARTICLE_BASE,
    STAGE_PARTICLES,
    STAGE_REALS,
    STAGE_ROTATION,
    STAGE_ROW_BASE,
    STAGE_ROWS,
    STAGE_SOFT,
    STAGE_TRANSLATION,
    ClearDeformable,
    ClearReactions,
    DeformablePool,
    SpawnDeformable,
)
from engine.physics.particles import (
    EMPTY,
    PARTICLE_SETTINGS,
    SET_CONTACT_QUERY,
    SET_STEP,
    WORLD_CONTACT,
    WORLD_FIELDS,
    WORLD_GRAVITY,
    WORLD_PLANE_NORMAL,
    WORLD_PLANE_OFFSET,
)
from engine.physics.vbd import (
    GPU_TEAM,
    ROW_KINDS,
    SOLVE_KINDS,
    DeformableTier,
    VbdOptions,
    VbdSubstep,
)
from engine.physics.world_file import write_storages

TIER_FILE = (
    Path(__file__).resolve().parents[4]
    / "assets"
    / "builtin"
    / "physics"
    / "deformable_tiers.json"
)
_REALS = {vd.f64: "f64", vd.f32: "f32"}
PROGRAMS = (
    "substep",
    "spawn",
    "clear",
    "reactions",
    "open",
    "surfaces",
    "close",
    "respond",
)


@dataclass(frozen=True)
class Tiers:
    """The tier file: the cooked solver `options`, the `longest_substep` (s) they hold stable and the `tiers`."""

    options: VbdOptions
    longest_substep: float
    tiers: tuple[DeformableTier, ...]


def load_tiers(path: Path = TIER_FILE) -> Tiers:
    document = json.loads(path.read_text())
    options = VbdOptions(substeps=1, reactions=True, **document["options"])
    tiers = []
    for entry in document["tiers"]:
        fields = dict(entry)
        fields["colliders"] = ColliderCapacity(**entry["colliders"])
        tiers.append(DeformableTier(**fields))
    return Tiers(options, float(document["longest_substep"]), tuple(tiers))


TIERS = load_tiers()


def asset_name(index: int, real, program: str) -> str:
    return f"tier{index}_{program}_{_REALS[real]}"


def program_id(index: int, real, program: str) -> str:
    return f"physics/deformables/{asset_name(index, real, program)}"


def world_name(index: int, real) -> str:
    return f"tier{index}_{_REALS[real]}"


def options(real) -> VbdOptions:
    return replace(TIERS.options, team=1 if real == vd.f64 else GPU_TEAM)


def module(index: int, real, program: str) -> vd.Module:
    tier = TIERS.tiers[index]
    if program == "substep":
        return VbdSubstep(real, tier, options(real))
    if program == "spawn":
        return SpawnDeformable(real, tier)
    if program == "clear":
        return ClearDeformable(real, tier)
    if program == "open":
        return OpenColliders(real, tier)
    if program == "surfaces":
        return OpenSurfaces(real, tier)
    if program == "close":
        return CloseColliders(real, tier)
    if program == "respond":
        return RespondColliders(real, tier)
    return ClearReactions(real, tier)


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


def storages(pool: DeformablePool) -> dict[str, vd.storage.TensorStorage]:
    """Every storage of the tier's Programs by leaf name; a name the Programs share is one storage."""
    named: dict[str, vd.storage.TensorStorage] = {}
    for forward, arguments in (
        (VbdSubstep.forward, pool.substep_arguments()),
        (SpawnDeformable.forward, pool.spawn_arguments()),
        (ClearDeformable.forward, pool.clear_arguments()),
        (ClearReactions.forward, pool.reactions_arguments()),
        (OpenColliders.forward, pool.open_arguments()),
        (OpenSurfaces.forward, pool.surfaces_arguments()),
        (CloseColliders.forward, pool.close_arguments()),
        (RespondColliders.forward, pool.respond_arguments()),
    ):
        for name, storage in _named(forward, arguments).items():
            if named.setdefault(name, storage) is not storage:
                raise ValueError(
                    f"the tier's Programs name two storages {name}"
                )
    return named


def layout(tier: DeformableTier, pool: DeformablePool) -> dict:
    """What the System reads off the world file: the tier's capacities and the fields of the rows it stages and
    writes."""
    c = tier.colliders
    return {
        "tier": {
            "worlds": tier.worlds,
            "particles": tier.particles,
            "rows": tier.rows,
            "faces": tier.faces,
            "edges": tier.edges,
            "entries": tier.entries,
            "neighbors": tier.neighbors,
            "nodes": tier.nodes,
            "blocks": tier.blocks,
            "attachments": tier.attachments,
            "colors": tier.colors,
            "heights": tier.heights,
            "first_row": tier.first_row,
        },
        "colliders": {
            "colliders": c.colliders,
            "vertices": c.vertices,
            "triangles": c.triangles,
            "bodies": c.bodies,
            "nodes": c.nodes,
            "neighbors": c.neighbors,
            "library": c.library,
            "width": c.width,
        },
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
        "max_blocks": MAX_BLOCKS,
        "longest_substep": TIERS.longest_substep,
        "reacting": bool(pool.substep_module.reacting),
        "empty": EMPTY,
        "kinds": {"solve": list(SOLVE_KINDS), "rows": list(ROW_KINDS)},
        "stage": dict(
            fields=STAGE_FIELDS,
            particles=STAGE_PARTICLES,
            rows=STAGE_ROWS,
            faces=STAGE_FACES,
            edges=STAGE_EDGES,
            neighbors=STAGE_NEIGHBORS,
            nodes=STAGE_NODES,
            soft=STAGE_SOFT,
            particle_base=STAGE_PARTICLE_BASE,
            row_base=STAGE_ROW_BASE,
            face_base=STAGE_FACE_BASE,
            edge_base=STAGE_EDGE_BASE,
            entry_base=STAGE_ENTRY_BASE,
            neighbor_base=STAGE_NEIGHBOR_BASE,
            node_base=STAGE_NODE_BASE,
            block=STAGE_BLOCK,
            entry_starts=STAGE_ENTRY_STARTS,
            reals=STAGE_REALS,
            material=STAGE_MATERIAL,
            rotation=STAGE_ROTATION,
            translation=STAGE_TRANSLATION,
            drag=STAGE_DRAG,
            mass=STAGE_MASS,
        ),
        "material": dict(
            fields=MATERIAL_FIELDS,
            density=MAT_DENSITY,
            young=MAT_YOUNG,
            poisson=MAT_POISSON,
            damping=MAT_DAMPING,
            thickness=MAT_THICKNESS,
            shell_bending=MAT_SHELL_BENDING,
            radius=MAT_RADIUS,
            rod_bending=MAT_ROD_BENDING,
        ),
        "hold": dict(none=HOLD_NONE, world=HOLD_WORLD),
        "soft": dict(
            fields=SOFT_FIELDS,
            vertex=SOFT_VERTEX,
            collider=SOFT_COLLIDER,
            row=SOFT_ROW,
        ),
        "node": dict(
            fields=NODE_FIELDS,
            escape=NODE_ESCAPE,
            face=NODE_FACE,
            height=NODE_HEIGHT,
        ),
        "clear": dict(
            fields=CLEAR_FIELDS,
            particles=CLEAR_PARTICLES,
            rows=CLEAR_ROWS,
            faces=CLEAR_FACES,
            edges=CLEAR_EDGES,
            nodes=CLEAR_NODES,
            attachments=CLEAR_ATTACHMENTS,
        ),
        "attachment": dict(fields=ATTACH_FIELDS),
        "settings": dict(
            fields=PARTICLE_SETTINGS, step=SET_STEP, query=SET_CONTACT_QUERY
        ),
        "world": dict(
            fields=WORLD_FIELDS,
            gravity=WORLD_GRAVITY,
            plane_normal=WORLD_PLANE_NORMAL,
            plane_offset=WORLD_PLANE_OFFSET,
            contact=WORLD_CONTACT,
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
    """The world file of tier `index`'s empty pool: no world has gravity, ground, colliders or deformables."""
    tier = TIERS.tiers[index]
    pool = DeformablePool(tier, real, options(real))
    for world in range(tier.worlds):
        pool.set_world(world, (0.0, 0.0, 0.0), None)
    pool.write_settings(TIERS.longest_substep)
    header = {
        "programs": [
            {"name": p, "id": program_id(index, real, p)} for p in PROGRAMS
        ],
        "worlds": tier.worlds,
        "dt": TIERS.longest_substep,
        "substeps": 1,
        "real": _REALS[real],
        "links": [],
        "layout": layout(tier, pool),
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
        prog="python -m engine.physics.deformable_tiers",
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

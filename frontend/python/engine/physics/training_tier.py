"""The world step of one training batch: a `world_step.Tier` whose capacities are what the batch's scene spawned, cooked
when training starts (specs/physics/world.md 8).

The engine's tiers (`world_step.TIERS`) hold up to 64 worlds and cook with the build; a batch of thousands of worlds
steps at a tier of its own, sized by what the physics System measured after spawning it, so no row of the Program is
unused. The cook writes the Program under a root the engine mounts and a tier file naming it; the System then steps
the batch at that tier (`PhysicsSystem::useTiers`). Only GPU targets cook at run time: a CPU Program is linked into
the engine when it builds.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import asdict, dataclass
from pathlib import Path

import vernon_dsl as vd
from vernon_dsl.program_assets import cook_program_asset

from engine.physics.tree_rows import (
    CLASS_LANES,
    ROW_COUPLINGS,
    ROW_LOOPS,
    ROW_TENDONS,
)
from engine.physics.world_step import Tier

ROOT = (
    Path(__file__).resolve().parents[4] / "transient" / "physics" / "training"
)
_REALS = {vd.f64: "f64", vd.f32: "f32"}
# A shape of a robot meets a shared ground at one pair; the second leaves room for a static shape beside it.
PAIRS_PER_SHAPE = 2


@dataclass(frozen=True)
class Measured:
    """What a batch's rows hold (`PhysicsSystem::Measure`): its body and shape rows, how many shape rows are static
    and how many have an SDF, the most dynamic shapes one world holds, its worlds, the rows of the largest contact cone
    its materials make, and per articulation the lanes its row needs."""

    bodies: int
    shapes: int
    static_shapes: int
    sdf_shapes: int
    world_shapes: int
    worlds: int
    cone: int
    articulation_lanes: tuple[int, ...]


def tier_for(
    measured: Measured,
    substeps: int,
    *,
    pairs: int | None = None,
    sdf_pairs: int = 0,
) -> Tier:
    """The tier that holds `measured` exactly: its articulations in the narrowest classes they fit, `pairs` candidate
    pairs, by default `PAIRS_PER_SHAPE` per dynamic shape, and the cone its materials make. Each cone row costs every
    island's Newton steps a row of work, so a batch without torsional or rolling friction steps cones of three: at
    4096 LittleDogs this halves the islands' solve against the engine tiers' six."""
    if measured.sdf_shapes and not sdf_pairs:
        raise ValueError("a batch with SDF shapes needs room for their pairs")
    classes: dict[int, int] = {}
    for lanes in measured.articulation_lanes:
        fitting = next((lane for lane in CLASS_LANES if lane >= lanes), None)
        if fitting is None:
            raise ValueError(
                f"an articulation needs {lanes} lanes, more than the widest class's {CLASS_LANES[-1]}"
            )
        classes[fitting] = classes.get(fitting, 0) + 1
    dynamic = measured.shapes - measured.static_shapes
    return Tier(
        bodies=max(measured.bodies, max(classes, default=1)),
        shapes=measured.shapes,
        pairs=pairs if pairs is not None else max(PAIRS_PER_SHAPE * dynamic, 1),
        sdf_pairs=sdf_pairs,
        worlds=measured.worlds,
        articulations=tuple(sorted(classes.items())),
        loops=ROW_LOOPS,
        substeps=substeps,
        cone=measured.cone,
        world_shapes=measured.world_shapes,
        couplings=ROW_COUPLINGS,
        tendons=ROW_TENDONS,
    )


def program_name(tier: Tier) -> str:
    """The training Program's id but its real suffix, from the tier's capacities."""
    digest = hashlib.sha256(
        json.dumps(asdict(tier), sort_keys=True).encode()
    ).hexdigest()[:16]
    return f"physics/training/{digest}"


def cook(tier: Tier, target: str, root: Path = ROOT) -> tuple[Path, Path]:
    """Cooks the f32 step and scene queries of `tier` for the GPU target `target` under `root/target`, and writes the
    tier file naming them beside. Returns the root the engine mounts and the tier file. A tier already cooked there
    cooks again only as far as the compile cache misses."""
    if target == "cpu":
        raise ValueError(
            "a CPU Program links into the engine when it builds, so it does not cook at run time"
        )
    real = vd.f32
    name = program_name(tier)
    mount = root / target
    for asset_id, program in (
        (f"{name}_{_REALS[real]}", tier.step(real)),
        (f"{name}_queries_{_REALS[real]}", tier.queries(real)),
    ):
        declaration = vd.program_asset(id=asset_id, program=program)
        cook_program_asset(
            program_asset=declaration, output=mount / asset_id, target=target
        )
    tier_file = mount / f"{name.rsplit('/', 1)[-1]}.tiers.json"
    tier_file.write_text(
        json.dumps(
            {
                "substeps": tier.substeps,
                "cone": tier.cone,
                "row_loops": tier.loops,
                "row_couplings": tier.couplings,
                "row_tendons": tier.tendons,
                "solver": _solver(),
                "tiers": [
                    {
                        "program": name,
                        "bodies": tier.bodies,
                        "shapes": tier.shapes,
                        "pairs": tier.pairs,
                        "sdf_pairs": tier.sdf_pairs,
                        "worlds": tier.worlds,
                        "articulations": [
                            list(entry) for entry in tier.articulations
                        ],
                    }
                ],
            },
            indent=2,
        )
    )
    return mount, tier_file


def _solver() -> dict:
    """The engine's solver settings, which every tier shares."""
    from engine.physics.world_step import TIER_FILE

    return json.loads(TIER_FILE.read_text())["solver"]

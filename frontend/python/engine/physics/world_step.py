"""The engine world's step Programs: a `ContactStep` per capacity tier of `assets/builtin/physics/world_tiers.json`
and beside it the tier's `SceneQueries`, over the same storages (architecture.md 11, design.md "The world's step",
"Scene queries").

A tier fixes the pools' capacities, its world count and its articulation rows' classes. The C++ physics System reads the
same tier file, takes the smallest tier that holds the world's worlds, bodies, shapes, pairs, SDF pairs and
articulations, and moves up a tier when one overflows. It allocates each storage the Program binds itself, by the
parameter's name, and fills it from the entities it spawns: no file carries a tier's storages. Every tier has one
substep and cones of all six rows, so a material's frictions never change which Program runs. `f64` tiers cook for the
CPU, `f32` ones for the GPUs.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import vernon_dsl as vd

from engine.physics.broadphase import ALL_PAIRS_LIMIT
from engine.physics.islands import ContactStep
from engine.physics.queries import SceneQueries
from engine.physics.tree_rows import RowLayout

TIER_FILE = (
    Path(__file__).resolve().parents[4]
    / "assets"
    / "builtin"
    / "physics"
    / "world_tiers.json"
)
_REALS = {vd.f64: "f64", vd.f32: "f32"}
# The f64 tiers run on the CPU, which runs a workgroup's lanes one after another and resumes each at every barrier, so
# there the workgroups that only stride their work and barrier often (an iterative island's conjugate-gradient steps, a
# world's refit rounds) take one lane, and a sort is one invocation rather than a launch per stage of a parallel one.
_SERIAL = {vd.f64: True, vd.f32: False}


@dataclass(frozen=True)
class Tier:
    """Pools of `bodies` body rows and `shapes` shape rows over `worlds` worlds, `pairs` candidate pairs a step of
    which `sdf_pairs` may have an SDF shape, and articulation rows of `articulations` classes (`tree_rows.RowLayout`)
    with `loops` loop closures, `couplings` couplings and `tendons` fixed tendons each. A row's links take body rows as
    their proxies, so a tier has no class wider than its bodies."""

    bodies: int
    shapes: int
    pairs: int
    sdf_pairs: int
    worlds: int
    articulations: tuple[tuple[int, int], ...]
    loops: int
    substeps: int
    cone: int
    # The most dynamic shapes one world holds, when the tier is cooked for a batch that measured it; else any world
    # may hold all of the tier's shapes.
    world_shapes: int | None = None
    couplings: int = 0
    tendons: int = 0

    def __post_init__(self) -> None:
        if max(lanes for lanes, _ in self.articulations) > self.bodies:
            raise ValueError(
                f"{self.name} has an articulation class wider than its {self.bodies} bodies"
            )
        if self.worlds < 1:
            raise ValueError(f"{self.name} has no world")

    @property
    def name(self) -> str:
        return f"tier{self.bodies}"

    @property
    def hierarchy(self) -> bool:
        """Whether a world may hold more dynamic shapes than its all-pairs test takes."""
        widest = self.shapes if self.world_shapes is None else self.world_shapes
        return widest > ALL_PAIRS_LIMIT

    def rows(self, real) -> RowLayout:
        return RowLayout(
            real,
            self.articulations,
            loops=self.loops,
            couplings=self.couplings,
            tendons=self.tendons,
        )

    def step(self, real) -> ContactStep:
        return ContactStep(
            real,
            self.substeps,
            self.bodies,
            self.shapes,
            self.pairs,
            self.worlds,
            self.cone,
            sdf_capacity=self.sdf_pairs,
            hierarchy=self.hierarchy,
            articulations=self.rows(real),
            serial=_SERIAL[real],
        )

    def queries(self, real) -> SceneQueries:
        return SceneQueries(
            real,
            self.shapes,
            self.worlds,
            hierarchy=self.hierarchy,
            serial=_SERIAL[real],
        )


def load_tiers(path: Path = TIER_FILE) -> tuple[Tier, ...]:
    document = json.loads(path.read_text())
    shared = {
        "loops": document["row_loops"],
        # A tier file without them has rows of no couplings and tendons (physics_system.cpp reads them alike).
        "couplings": document.get("row_couplings", 0),
        "tendons": document.get("row_tendons", 0),
        "substeps": document["substeps"],
        "cone": document["cone"],
    }
    return tuple(
        Tier(
            bodies=tier["bodies"],
            shapes=tier["shapes"],
            pairs=tier["pairs"],
            sdf_pairs=tier["sdf_pairs"],
            worlds=tier["worlds"],
            articulations=tuple(
                (int(lanes), int(rows)) for lanes, rows in tier["articulations"]
            ),
            **shared,
        )
        for tier in document["tiers"]
    )


TIERS = load_tiers()


def asset_name(tier: Tier, real) -> str:
    return f"{tier.name}_{_REALS[real]}"


def queries_name(tier: Tier, real) -> str:
    """The tier's queries Program, which the System names by the step's with `_queries` before the real."""
    return f"{tier.name}_queries_{_REALS[real]}"


for _tier in TIERS:
    for _real in _REALS:
        globals()[asset_name(_tier, _real)] = vd.program_asset(
            id=f"physics/world/{asset_name(_tier, _real)}",
            program=_tier.step(_real),
        )
        globals()[queries_name(_tier, _real)] = vd.program_asset(
            id=f"physics/world/{queries_name(_tier, _real)}",
            program=_tier.queries(_real),
        )

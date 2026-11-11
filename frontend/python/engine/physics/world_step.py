"""The engine world's step Programs: a `ContactStep` per capacity tier, and the manifest the C++ physics System binds
each with (architecture.md 11, design.md "The world's step").

A tier fixes the pools' capacities and its articulation rows' classes, so its Program allocates its scratch once; the
System takes the smallest tier that holds the world's bodies, shapes, pairs, SDF pairs and articulations, and moves
up a tier when one overflows. Every tier has one world, one substep and cones of all six rows, so a material's
frictions never change which Program runs. `f64` tiers cook for the CPU, `f32` ones for the GPUs.

    python -m engine.physics.world_step tier16_f64 -o <dir>

writes `<dir>/tier16_f64.world.json` and `.world.bin` for the Program `world_step.py:tier16_f64` declares, in the
world file format of `programs.py`: per storage its leaf name, type and shape at the tier's capacities, with its
initial contents; and under `layout` the constants the System's mirrored rows must match.
"""

from __future__ import annotations

import argparse
import inspect
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import vernon_dsl as vd

from engine.physics import islands, kernels, narrowphase, sdf, template
from engine.physics.bodies import (
    BODY_LANES,
    LINK_GROUP,
    PARTICLE,
    STATIC,
    Scene,
    shape_columns,
)
from engine.physics.broadphase import ALL_PAIRS_LIMIT, PLANE_REACH
from engine.physics.islands import FRAME_FIELDS, ContactRows, ContactStep
from engine.physics.model import SolverOptions
from engine.physics.pools import Pool
from engine.physics.programs import write_storages
from engine.physics.tree_rows import RowLayout

CONE_SIZE = 6
SUBSTEPS = 1
_REALS = {vd.f64: "f64", vd.f32: "f32"}
# The f64 tiers run on the CPU, which runs a workgroup's lanes one after another and resumes each at every barrier, so
# there the workgroups that only stride their work and barrier often (an iterative island's conjugate-gradient steps, a
# world's refit rounds) take one lane, and a sort is one invocation rather than a launch per stage of a parallel one.
_SERIAL = {vd.f64: True, vd.f32: False}


@dataclass(frozen=True)
class Tier:
    """Pools of `bodies` body rows and `shapes` shape rows, `pairs` candidate pairs a step of which `sdf_pairs` may
    have an SDF shape, and articulation rows of `articulations` classes (`tree_rows.RowLayout`). A row's links take
    body rows as their proxies, so a tier has no class wider than its bodies."""

    bodies: int
    shapes: int
    pairs: int
    sdf_pairs: int
    articulations: tuple[tuple[int, int], ...]

    def __post_init__(self) -> None:
        if max(lanes for lanes, _ in self.articulations) > self.bodies:
            raise ValueError(
                f"{self.name} has an articulation class wider than its {self.bodies} bodies"
            )

    @property
    def name(self) -> str:
        return f"tier{self.bodies}"

    @property
    def hierarchy(self) -> bool:
        return self.shapes > ALL_PAIRS_LIMIT

    def rows(self, real) -> RowLayout:
        return RowLayout(real, self.articulations)

    def step(self, real) -> ContactStep:
        return ContactStep(
            real,
            SUBSTEPS,
            self.bodies,
            self.shapes,
            self.pairs,
            1,
            CONE_SIZE,
            sdf_capacity=self.sdf_pairs,
            hierarchy=self.hierarchy,
            articulations=self.rows(real),
            serial=_SERIAL[real],
        )

    def scene(self, real) -> Scene:
        """An empty scene at the tier's capacities, its cones of `CONE_SIZE` rows."""
        scene = Scene(
            1,
            real=real,
            capacity=self.bodies,
            pair_capacity=self.pairs,
            sdf_pair_capacity=self.sdf_pairs,
            articulation_classes=self.articulations,
        )
        scene.shapes = Pool(shape_columns(real), self.shapes)
        slots = narrowphase.slot_count(self.pairs, self.sdf_pairs)
        scene.cones = ContactRows(
            bodies=vd.storage.zeros(dtype=vd.i32, shape=(slots, 2)),
            sizes=vd.storage.zeros(dtype=vd.i32, shape=(slots,)),
            bounds=vd.storage.zeros(dtype=real, shape=(slots,)),
            frames=vd.storage.zeros(dtype=real, shape=(slots, FRAME_FIELDS)),
            fields=vd.storage.zeros(dtype=real, shape=(slots, CONE_SIZE, 2)),
        )
        scene.impulses = vd.storage.zeros(dtype=real, shape=(slots, CONE_SIZE))
        scene.link_cones = vd.storage.zeros(
            dtype=real, shape=(slots, 2, CONE_SIZE, 6)
        )
        return scene


TIERS = (
    Tier(16, 32, 64, 8, ((16, 1),)),
    Tier(32, 64, 128, 8, ((16, 1), (32, 1))),
    Tier(128, 256, 512, 32, ((16, 4), (32, 2), (64, 1))),
    Tier(256, 512, 1024, 32, ((16, 12), (32, 2), (64, 1))),
    Tier(1024, 2048, 4096, 128, ((16, 16), (32, 8), (64, 8))),
)


def asset_name(tier: Tier, real) -> str:
    return f"{tier.name}_{_REALS[real]}"


def storages(tier: Tier, real) -> dict[str, vd.storage.TensorStorage]:
    """The tier's step's storages by leaf name, as its Program's parameters name them."""
    scene = tier.scene(real)
    scene.write_settings(0.01, SUBSTEPS)
    arguments = scene.step_arguments()
    names = list(inspect.signature(ContactStep.forward).parameters)[1:]
    named = {}
    for name, value in zip(names, arguments, strict=True):
        if isinstance(value, vd.storage.TensorStorage):
            named[name] = value
        elif not isinstance(value, np.generic):
            named.update(
                {
                    f"{name}.{field}": storage
                    for field, storage in vars(value).items()
                }
            )
    return named


def layout(tier: Tier, real) -> dict:
    """What the System's mirrored rows assume, for it to check against its own constants."""
    solver = SolverOptions.for_real(real)
    return {
        "tier": {
            "bodies": tier.bodies,
            "shapes": tier.shapes,
            "pairs": tier.pairs,
            "sdf_pairs": tier.sdf_pairs,
            "cone": CONE_SIZE,
        },
        "body_lanes": BODY_LANES,
        "static": STATIC,
        "particle": PARTICLE,
        "link_group": LINK_GROUP,
        "manifold_points": narrowphase.MANIFOLD_POINTS,
        "face": narrowphase.FACE,
        "plane_reach": PLANE_REACH,
        "shape_kinds": {
            kind.name.lower(): int(kind) for kind in template.ShapeKind
        },
        "sdf": {
            "brick": sdf.BRICK,
            "point_chunk": sdf.POINT_CHUNK,
            "frame_width": narrowphase.SDF_FRAME,
            "range_width": narrowphase.SDF_RANGES,
        },
        "material_fields": {
            "friction": template.MAT_FRICTION,
            "torsional": template.MAT_TORSIONAL,
            "rolling": template.MAT_ROLLING,
            "restitution": template.MAT_RESTITUTION,
            "stiffness": template.MAT_STIFFNESS,
            "dissipation": template.MAT_DISSIPATION,
            "friction_combine": template.MAT_FRICTION_COMBINE,
            "restitution_combine": template.MAT_RESTITUTION_COMBINE,
            "pressure_slope": template.MAT_PRESSURE_SLOPE,
            "hydro_dissipation": template.MAT_HYDRO_DISSIPATION,
            "count": template.MAT_FIELDS,
        },
        "settings": {
            "step": kernels.SET_STEP,
            "frame_step": kernels.SET_FRAME_STEP,
            "sleep_time": kernels.SET_SLEEP_TIME,
            "sleep_speed": kernels.SET_SLEEP_SPEED,
            "sleep_spin": kernels.SET_SLEEP_SPIN,
            "count": kernels.SETTINGS,
        },
        "solver": {
            "relative_tolerance": solver.relative_tolerance,
            "absolute_tolerance": solver.absolute_tolerance,
            "newton_iterations": solver.newton_iterations,
        },
        "stats": {"islands": islands.STAT_ISLANDS, "count": islands.STATS},
        "bounce_speed": kernels.BOUNCE_SPEED,
        "margin_speed": kernels.MARGIN_SPEED,
        "articulations": articulation_layout(tier.rows(real)),
    }


def articulation_layout(rows: RowLayout) -> dict:
    """The articulation rows' classes and extents, and the fields a row's storages hold (`kernels.py` Topology,
    Parameters, Control), for the System to pack a template's row as `tree_rows.ArticulationRows.add` does."""
    sizes = rows.sizes
    return {
        "classes": [
            {"lanes": lanes, "rows": count, "start": start}
            for start, (lanes, count) in zip(
                rows.starts, rows.classes, strict=True
            )
        ],
        "sizes": {
            name: sizes[name]
            for name in (
                "links",
                "dofs",
                "configs",
                "loops",
                "constraints",
                "dense_rows",
            )
        },
        "size_fields": {
            "links": kernels.SIZE_LINKS,
            "dofs": kernels.SIZE_DOFS,
            "configs": kernels.SIZE_CONFIGS,
            "loops": kernels.SIZE_LOOPS,
            "contacts": kernels.SIZE_CONTACTS,
            "count": kernels.SIZE_FIELDS,
        },
        "joint_types": {
            joint.name.lower(): int(joint) for joint in template.JointType
        },
        "loop_kinds": {
            kind.name.lower(): int(kind) for kind in template.LoopKind
        },
        "motor_controls": {
            control.name.lower(): int(control)
            for control in template.MotorControl
        },
        "dof_fields": {
            "armature": template.DOF_ARMATURE,
            "damping": template.DOF_DAMPING,
            "frictionloss": template.DOF_FRICTIONLOSS,
            "stiffness": template.DOF_STIFFNESS,
            "springref": template.DOF_SPRINGREF,
            "lower": template.DOF_LOWER,
            "upper": template.DOF_UPPER,
            "limited": template.DOF_LIMITED,
            "count": template.DOF_FIELDS,
        },
        "actuator_fields": {
            "control": template.ACT_CONTROL,
            "gear": template.ACT_GEAR,
            "kp": template.ACT_KP,
            "kv": template.ACT_KV,
            "effort": template.ACT_EFFORT,
            "saturation": template.ACT_SATURATION,
            "velocity_limit": template.ACT_VELOCITY_LIMIT,
            "low": template.ACT_LOW,
            "high": template.ACT_HIGH,
            "flags": template.ACT_FLAGS,
            "count": template.ACT_FIELDS,
        },
        "actuator_flags": {
            "has_range": template.ACT_HAS_RANGE,
            "has_dc": template.ACT_HAS_DC,
        },
    }


def write_manifest(tier: Tier, real, directory: Path) -> Path:
    name = asset_name(tier, real)
    header = {
        "id": f"physics/world/{name}",
        "worlds": 1,
        "dt": 0.0,
        "substeps": SUBSTEPS,
        "real": _REALS[real],
        "links": [],
        "layout": layout(tier, real),
    }
    return write_storages(header, storages(tier, real), name, directory)


_ASSETS = {
    asset_name(tier, real): (tier, real) for tier in TIERS for real in _REALS
}
for _name, (_tier, _real) in _ASSETS.items():
    globals()[_name] = vd.program_asset(
        id=f"physics/world/{_name}", program=_tier.step(_real)
    )


def _main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m engine.physics.world_step",
        description=__doc__.split("\n")[0],
    )
    parser.add_argument(
        "asset",
        choices=sorted(_ASSETS),
        help="the tier's Program, named as its asset declaration",
    )
    parser.add_argument("-o", "--output", type=Path, required=True)
    arguments = parser.parse_args(argv)
    vd.init(arch=vd.cpu)
    tier, real = _ASSETS[arguments.asset]
    print(write_manifest(tier, real, arguments.output))
    return 0


if __name__ == "__main__":
    sys.exit(_main(sys.argv[1:]))

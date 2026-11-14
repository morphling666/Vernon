"""The engine's cooked deformables (architecture.md 7.4): per asset a Program of one block descent substep
(`vbd.VbdSubstep`) and the world file the physics System binds it with, under builtin/physics/deformables.

The substep specializes on its mesh and on a collider capacity (`vbd.ColliderCapacity`), not on any collider: each
step the System writes the colliders near the deformable into the collider tables, groups those of one free body
into a responding body, places the rest mesh by the entity's pose at its first step, moves each collider from
where its body or link starts a step to where the rigid step takes it, runs the substeps, and hands the reactions
back as coupling.py does. A plane among the colliders becomes the substep's ground. The world file's layout names
what the System reads and writes between substeps.
"""

from __future__ import annotations

import argparse
import inspect
import sys
from dataclasses import dataclass, replace
from functools import cache
from pathlib import Path

import vernon_dsl as vd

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
from engine.physics.deformable_cook import CookedDeformables
from engine.physics.deformable_sources import (
    MANIFEST_SUFFIX,
    SourcedDeformable,
    cook_manifest,
    manifests,
)
from engine.physics.particles import (
    PARTICLE_SETTINGS,
    SET_CONTACT,
    SET_CONTACT_QUERY,
    SET_DECAY,
    SET_PLANE_NORMAL,
    SET_PLANE_OFFSET,
    SET_STEP,
)
from engine.physics.programs import write_storages
from engine.physics.vbd import (
    GPU_TEAM,
    DeformablePlan,
    DeformableWorld,
    VbdOptions,
    VbdSubstep,
    plan_deformables,
)

_REALS = {vd.f64: "f64", vd.f32: "f32"}
# The authored deformables (`*.deformable.json`).
SOURCES = (
    Path(__file__).resolve().parents[4]
    / "assets"
    / "builtin"
    / "physics"
    / "deformables"
)
# The frame step the world file's settings are written for; the System rewrites the step's fields for another.
COOKED_STEP = 1.0 / 60.0
# What an engine deformable touches at once: the System keeps the colliders nearest it within this.
ENGINE_CAPACITY = ColliderCapacity(
    colliders=16, vertices=2048, triangles=4096, bodies=8
)


@dataclass(frozen=True)
class DeformableAsset:
    """The deformable `manifest` authors (deformable_sources.py), touching up to `capacity` colliders."""

    manifest: Path
    capacity: ColliderCapacity = ENGINE_CAPACITY

    @property
    def name(self) -> str:
        return self.manifest.name[: -len(MANIFEST_SUFFIX)]

    def asset_name(self, real) -> str:
        return f"{self.name}_{_REALS[real]}"

    def program_id(self, real) -> str:
        return f"physics/deformables/{self.asset_name(real)}"

    @cache  # noqa: B019 - the assets are module constants
    def source(self) -> SourcedDeformable:
        return cook_manifest(self.manifest)

    def vbd_options(self, real) -> VbdOptions:
        return replace(
            self.source().options,
            reactions=True,
            team=1 if real == vd.f64 else GPU_TEAM,
        )

    def deformables(self) -> CookedDeformables:
        return self.source().cooked

    def plan(self, real) -> DeformablePlan:
        return plan_deformables(
            self.deformables(), self.vbd_options(real), self.capacity
        )

    def substep(self, real) -> VbdSubstep:
        return self.plan(real).substep(real)

    def world(self, real) -> DeformableWorld:
        world = DeformableWorld(
            self.deformables(),
            real,
            self.vbd_options(real),
            capacity=self.capacity,
        )
        world.write_settings(COOKED_STEP / world.options.substeps)
        return world


def storages(world: DeformableWorld) -> dict[str, vd.storage.TensorStorage]:
    """The world's storages by leaf name, as its substep's Program's parameters name them."""
    names = list(inspect.signature(VbdSubstep.forward).parameters)[1:]
    named = {}
    for name, value in zip(names, world.substep_arguments(), strict=True):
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


def layout(world: DeformableWorld, source: SourcedDeformable) -> dict:
    """What the System reads off the world file: the particles, the simulation and render meshes, the collider
    capacity, and the fields of the rows it writes."""
    c = world.capacity
    return {
        "particles": world.cooked.particles,
        "mesh": source.mesh_json(),
        "render": source.render.to_json(),
        "capacity": {
            "colliders": c.colliders,
            "vertices": c.vertices,
            "triangles": c.triangles,
            "nodes": c.nodes,
            "neighbors": c.neighbors,
            "bodies": c.bodies,
        },
        "reacting": bool(world.substep_module.reacting),
        "drag": world.options.drag,
        "settings": {
            "fields": PARTICLE_SETTINGS,
            "step": SET_STEP,
            "decay": SET_DECAY,
            "contact": SET_CONTACT,
            "plane_normal": SET_PLANE_NORMAL,
            "plane_offset": SET_PLANE_OFFSET,
            "query": SET_CONTACT_QUERY,
        },
        "triangle": {
            "fields": TRI_FIELDS,
            "corners": TRI_CORNERS,
            "edge_owned": TRI_EDGE_OWNED,
            "vertex_owned": TRI_VERTEX_OWNED,
        },
        "pose": {
            "fields": POSE_FIELDS,
            "rotation": POSE_ROTATION,
            "position": POSE_POSITION,
            "linear": POSE_LINEAR,
            "angular": POSE_ANGULAR,
        },
        "body": {
            "fields": BODY_FIELDS,
            "inverse_mass": BODY_INVERSE_MASS,
            "inverse_inertia": BODY_INVERSE_INERTIA,
            "center": BODY_CENTER,
            "linear": BODY_LINEAR,
            "turned": BODY_TURNED,
            "pushed": BODY_PUSHED,
        },
    }


def write_manifest(asset: DeformableAsset, real, directory: Path) -> Path:
    world = asset.world(real)
    header = {
        "id": asset.program_id(real),
        "worlds": 1,
        "dt": COOKED_STEP,
        "substeps": world.options.substeps,
        "real": _REALS[real],
        "links": [],
        "layout": layout(world, asset.source()),
    }
    return write_storages(
        header, storages(world), asset.asset_name(real), directory
    )


ASSETS = {
    asset.name: asset for asset in map(DeformableAsset, manifests(SOURCES))
}
_VARIANTS = {
    asset.asset_name(real): (asset, real)
    for asset in ASSETS.values()
    for real in _REALS
}
for _name, (_asset, _real) in _VARIANTS.items():
    globals()[_name] = vd.program_asset(
        id=_asset.program_id(_real), program=_asset.substep(_real)
    )


def _main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m engine.physics.deformable_assets",
        description=__doc__.split("\n")[0],
    )
    parser.add_argument(
        "asset",
        choices=sorted(_VARIANTS),
        help="the asset's Program, named as its declaration",
    )
    parser.add_argument("-o", "--output", type=Path, required=True)
    arguments = parser.parse_args(argv)
    vd.init(arch=vd.cpu)
    asset, real = _VARIANTS[arguments.asset]
    print(write_manifest(asset, real, arguments.output))
    return 0


if __name__ == "__main__":
    sys.exit(_main(sys.argv[1:]))

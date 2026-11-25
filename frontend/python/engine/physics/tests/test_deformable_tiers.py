"""The engine's pooled deformables' tiers (deformable_tiers.py)."""

from __future__ import annotations

import inspect
import json

import numpy as np
import vernon_dsl as vd
from engine.physics.deformable_contact import box_collider, convex_collider
from engine.physics.deformable_coupling import (
    CloseColliders,
    OpenColliders,
    OpenSurfaces,
    RespondColliders,
)
from engine.physics.deformable_pool import (
    ClearDeformable,
    ClearReactions,
    SpawnDeformable,
)
from engine.physics.deformable_tiers import (
    PROGRAMS,
    TIERS,
    program_id,
    write_world,
)
from engine.physics.particles import PARTICLE_SETTINGS
from engine.physics.vbd import VbdSubstep


def _planes(mesh) -> set[tuple]:
    corners = mesh.vertices[mesh.triangles]
    normals = np.cross(
        corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]
    )
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    offsets = np.einsum("ij,ij->i", normals, corners[:, 0])
    return {
        tuple(np.round(np.append(n, d), 9))
        for n, d in zip(normals, offsets, strict=True)
    }


def test_a_box_collider_without_a_hull_has_the_hulls_outward_faces():
    half = (0.3, 0.03, 0.05)
    box = box_collider(half)
    hull = convex_collider(box.vertices)
    assert box.triangles.shape == (12, 3)
    assert _planes(box) == _planes(hull)
    assert len(_planes(box)) == 6
    edges = np.sort(box.triangles[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2), axis=1)
    _, counts = np.unique(edges, axis=0, return_counts=True)
    assert np.all(counts == 2), "every edge joins two triangles"


def test_a_tiers_world_file_holds_its_programs_storages_and_the_layout_the_system_reads(
    tmp_path,
):
    index = len(TIERS.tiers) - 1
    tier = TIERS.tiers[index]
    path = write_world(index, vd.f64, tmp_path)
    world = json.loads(path.read_text())
    assert world["programs"] == [
        {"name": p, "id": program_id(index, vd.f64, p)} for p in PROGRAMS
    ]
    assert world["programs"][0] == {
        "name": "substep",
        "id": "physics/deformables/tier1_substep_f64",
    }
    names = {entry["name"].split(".")[0] for entry in world["storages"]}
    parameters = set()
    for module in (
        VbdSubstep,
        SpawnDeformable,
        ClearDeformable,
        ClearReactions,
        OpenColliders,
        OpenSurfaces,
        CloseColliders,
        RespondColliders,
    ):
        parameters |= set(
            list(inspect.signature(module.forward).parameters)[1:]
        )
    assert names == parameters
    layout = world["layout"]
    assert layout["tier"]["particles"] == tier.particles
    assert layout["tier"]["first_row"] == tier.first_row
    assert layout["reacting"]
    shapes = {entry["name"]: entry["shape"] for entry in world["storages"]}
    c = tier.colliders
    assert shapes["colliders.triangles"] == [
        c.triangles,
        layout["triangle"]["fields"],
    ]
    assert shapes["colliders.links"] == [c.nodes, 2]
    assert shapes["ignores"] == [c.colliders]
    assert shapes["staging.reals"] == [layout["stage"]["reals"]]
    assert shapes["staging.counts"] == [layout["stage"]["fields"]]

    blob = (tmp_path / world["data"]).read_bytes()
    (settings,) = [
        entry for entry in world["storages"] if entry["name"] == "settings"
    ]
    values = np.frombuffer(
        blob,
        dtype=np.float64,
        count=PARTICLE_SETTINGS,
        offset=settings["offset"],
    )
    np.testing.assert_array_equal(
        values, TIERS.options.settings_row(TIERS.longest_substep)
    )

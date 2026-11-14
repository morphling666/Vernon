"""The engine's cooked deformables (deformable_assets.py)."""

from __future__ import annotations

import inspect
import json

import numpy as np
import vernon_dsl as vd
from engine.physics.deformable_assets import (
    ASSETS,
    COOKED_STEP,
    storages,
    write_manifest,
)
from engine.physics.deformable_contact import box_collider, convex_collider
from engine.physics.particles import PARTICLE_SETTINGS
from engine.physics.vbd import VbdSubstep, particle_settings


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


def test_an_assets_world_file_holds_its_substeps_storages_and_the_layout_the_system_reads(
    tmp_path,
):
    asset = ASSETS["hammock"]
    path = write_manifest(asset, vd.f64, tmp_path)
    world = json.loads(path.read_text())
    assert world["id"] == "physics/deformables/hammock_f64"
    options = asset.source().options
    assert world["substeps"] == options.substeps
    names = [entry["name"] for entry in world["storages"]]
    deformables = asset.world(vd.f64)
    assert names == list(storages(deformables))
    parameters = list(inspect.signature(VbdSubstep.forward).parameters)[1:]
    assert {name.split(".")[0] for name in names} == set(parameters)

    layout = world["layout"]
    cooked = asset.deformables()
    assert layout["particles"] == cooked.particles
    capacity = asset.capacity
    assert layout["capacity"] == {
        "colliders": capacity.colliders,
        "vertices": capacity.vertices,
        "triangles": capacity.triangles,
        "nodes": capacity.nodes,
        "neighbors": capacity.neighbors,
        "bodies": capacity.bodies,
    }
    assert layout["reacting"]
    shapes = {entry["name"]: entry["shape"] for entry in world["storages"]}
    assert shapes["colliders.triangles"] == [
        capacity.triangles,
        layout["triangle"]["fields"],
    ]
    assert shapes["colliders.links"] == [capacity.nodes, 2]
    assert shapes["colliders.neighbor_offsets"] == [capacity.vertices + 1]
    assert shapes["body_offsets"] == [capacity.bodies + 1]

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
        values,
        particle_settings(deformables.options, COOKED_STEP / options.substeps),
    )

    assert layout["mesh"] == {"kind": "cloth"}
    render = layout["render"]
    vertices = len(render["positions"]) // 3
    assert vertices == 2 * cooked.particles, (
        "a cloth draws a front and a back sheet"
    )
    assert len(render["triangles"]) == 2 * 3 * 2 * 16 * 16
    for field, width in (
        ("uvs", 2),
        ("corners", 4),
        ("weights", 4),
        ("offsets", 3),
        ("axes", 3),
        ("rings", 4),
    ):
        assert len(render[field]) == width * vertices, field
    assert (
        max(render["triangles"]) < vertices and max(render["rings"]) < vertices
    )


def test_an_assets_substep_cooks_from_its_plan_alone():
    """The Program cooker builds the substep without a device or any collider."""
    for asset in ASSETS.values():
        for real in (vd.f64, vd.f32):
            substep = asset.substep(real)
            assert substep.collider_count == asset.capacity.colliders
            assert substep.reacting and substep.bodies == asset.capacity.bodies

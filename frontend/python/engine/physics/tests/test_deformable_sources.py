"""Authored deformables into cooked ones and their render meshes (deformable_sources.py)."""

import json
from pathlib import Path

import numpy as np
from engine.physics.deformable_cook import (
    TETS,
    TRIANGLES,
    ClothMaterial,
    DeformableBuilder,
    grid_cloth,
)
from engine.physics.deformable_sources import (
    TUBE_SIDES,
    bcc_lattice,
    cook_manifest,
    read_obj,
    winding_numbers,
)

SOURCES = (
    Path(__file__).resolve().parents[5]
    / "assets"
    / "builtin"
    / "physics"
    / "deformables"
)
MODELS = (
    Path(__file__).resolve().parents[5] / "assets" / "tests" / "models" / "obj"
)


def _blend(source, positions=None) -> np.ndarray:
    """The render mesh's points from the particles, as the runtime places them at rest."""
    r = source.render
    x = source.cooked.positions if positions is None else positions
    return np.einsum("vk,vki->vi", r.weights, x[r.corners]) + r.offsets


def _ring_frames(render) -> tuple[np.ndarray, np.ndarray]:
    """Per render vertex the normal and tangent its ring gives at rest, as the runtime forms them."""
    p = render.positions[render.rings]
    tangent = p[:, 0] - p[:, 2]
    return np.cross(tangent, p[:, 1] - p[:, 3]), tangent


def _vertex_normals(render) -> np.ndarray:
    a, b, c = (render.positions[render.triangles[:, k]] for k in range(3))
    normals = np.zeros_like(render.positions)
    for k in range(3):
        np.add.at(normals, render.triangles[:, k], np.cross(b - a, c - a))
    return normals


def _faces_shared_at_most_twice(tets: np.ndarray) -> bool:
    faces = np.sort(
        np.concatenate(
            [
                tets[:, [1, 2, 3]],
                tets[:, [0, 2, 3]],
                tets[:, [0, 1, 3]],
                tets[:, [0, 1, 2]],
            ]
        ),
        1,
    )
    return np.unique(faces, axis=0, return_counts=True)[1].max() <= 2


def test_the_hammock_manifest_cooks_the_sheet_it_authors():
    source = cook_manifest(SOURCES / "hammock.deformable.json")
    positions, triangles = grid_cloth((0.6, 0.6), (16, 16), (-0.3, -0.3, 0.0))
    edge = np.isclose(np.abs(positions[:, :2]), 0.3).any(axis=1)
    builder = DeformableBuilder()
    builder.add_cloth(
        positions,
        triangles,
        ClothMaterial(stretch=5e3, damping=2e-3),
        pinned=np.flatnonzero(edge),
    )
    expected = builder.build()
    np.testing.assert_array_equal(source.cooked.positions, expected.positions)
    np.testing.assert_array_equal(source.cooked.pinned, expected.pinned)
    np.testing.assert_array_equal(
        source.cooked.records[TRIANGLES], expected.records[TRIANGLES]
    )
    assert source.options.substeps == 10 and source.options.ground is None
    np.testing.assert_array_equal(_blend(source), source.render.positions)


def test_a_cloth_draws_both_sides_whose_rings_face_apart():
    r = cook_manifest(SOURCES / "hammock.deformable.json").render
    n = 17 * 17
    assert r.positions.shape[0] == 2 * n
    np.testing.assert_array_equal(r.corners[:n], r.corners[n:])
    normal, tangent = _ring_frames(r)
    assert np.all(normal[:n, 2] > 0.0) and np.all(normal[n:, 2] < 0.0)
    np.testing.assert_allclose(normal[:, :2], 0.0, atol=1e-12)
    assert np.all(tangent[:, 0] > 0.0), (
        "the tangent runs along the uv's u, the sheet's x"
    )
    # An inner vertex's ring is its four grid neighbors: central differences.
    center = 8 * 17 + 8
    np.testing.assert_array_equal(
        r.rings[center], [center + 1, center + 17, center - 1, center - 17]
    )
    back = np.cross(
        *(
            r.positions[r.triangles[2 * 16 * 16 :, k]]
            - r.positions[r.triangles[2 * 16 * 16 :, 0]]
            for k in (1, 2)
        )
    )
    assert np.all(back[:, 2] < 0.0), "the back sheet winds the other way"


def test_a_strip_curtain_is_strips_whose_render_triangles_stay_in_their_strip():
    source = cook_manifest(SOURCES / "strip_curtain.deformable.json")
    r = source.render
    assert source.cooked.particles == 6 * 5 * 13
    strip = r.corners[:, 0] // (5 * 13)
    assert np.all(strip[r.triangles] == strip[r.triangles[:, :1]])
    assert np.all(source.cooked.positions[source.cooked.pinned == 1, 2] == 0.45)
    np.testing.assert_allclose(_blend(source), r.positions)


def test_a_jelly_cube_renders_its_boundary_flat_per_side():
    source = cook_manifest(SOURCES / "jelly_cube.deformable.json")
    r = source.render
    assert r.triangles.shape[0] == 6 * 2 * 5 * 5
    assert r.positions.shape[0] == 6 * 6 * 6
    a, b, c = (r.positions[r.triangles[:, k]] for k in range(3))
    normals = np.cross(b - a, c - a)
    outward = (a + b + c) / 3.0 - np.array([0.0, 0.0, 0.1])
    assert np.all(np.einsum("ti,ti->t", normals, outward) > 0.0)
    ring_normals, _ = _ring_frames(r)
    flat = _vertex_normals(r)
    np.testing.assert_allclose(
        ring_normals / np.linalg.norm(ring_normals, axis=1, keepdims=True),
        flat / np.linalg.norm(flat, axis=1, keepdims=True),
        atol=1e-12,
    )
    assert _faces_shared_at_most_twice(source.cooked.elements[TETS])
    np.testing.assert_allclose(_blend(source), r.positions)


def test_a_bcc_lattice_conforms_and_fills_its_padded_box():
    positions, tets = bcc_lattice(np.zeros(3), np.ones(3), 0.5)
    x0 = positions[tets[:, 0]]
    volume = (
        np.einsum(
            "ti,ti->t",
            positions[tets[:, 1]] - x0,
            np.cross(positions[tets[:, 2]] - x0, positions[tets[:, 3]] - x0),
        )
        / 6
    )
    assert np.all(volume > 0.0)
    assert _faces_shared_at_most_twice(tets)
    # Each two face-adjacent centers of the padded 4^3 cells span an octahedron of h^3 / 3 in four tets.
    pairs = 3 * 4 * 4 * 3
    assert tets.shape[0] == 4 * pairs
    assert np.isclose(volume.sum(), pairs * 0.5**3 / 3.0)


def test_winding_numbers_tell_inside_from_outside_a_closed_mesh():
    points, triangles, vertex_points, _ = read_obj(
        MODELS / "capsule" / "capsule.obj"
    )
    center = points.mean(axis=0)
    far = center + 10.0 * np.ptp(points, axis=0)
    numbers = winding_numbers(
        np.stack([center, far]), points, vertex_points[triangles]
    )
    np.testing.assert_allclose(np.abs(numbers), [1.0, 0.0], atol=1e-6)


def test_a_mesh_solid_embeds_its_render_mesh_in_a_carved_lattice(tmp_path):
    manifest = tmp_path / "bunny.deformable.json"
    source_mesh = MODELS / "bunny_head" / "Bunny_head.obj"
    points, _, _, _ = read_obj(source_mesh)
    cell = float(np.ptp(points, axis=0).max()) / 8.0
    manifest.write_text(
        json.dumps({"kind": "solid", "mesh": str(source_mesh), "cell": cell})
    )
    source = cook_manifest(manifest)
    tets = source.cooked.elements[TETS].astype(np.int64)
    assert _faces_shared_at_most_twice(tets)
    np.testing.assert_allclose(
        _blend(source), source.render.positions, atol=1e-9
    )
    assert source.render.weights.min() >= -1e-9, (
        "every render point lies in its tet"
    )
    moved = source.cooked.positions * 2.0 + 1.0
    np.testing.assert_allclose(
        _blend(source, moved), source.render.positions * 2.0 + 1.0, atol=1e-9
    )
    ring_normals, _ = _ring_frames(source.render)
    agree = (
        np.einsum("vi,vi->v", ring_normals, _vertex_normals(source.render))
        > 0.0
    )
    assert agree.mean() > 0.97, (
        "an irregular mesh's rings face its surface's way"
    )


def test_a_cable_is_a_tube_of_rings_about_its_particles():
    source = cook_manifest(SOURCES / "cable.deformable.json")
    r = source.render
    assert r.positions.shape[0] == 33 * TUBE_SIDES
    np.testing.assert_allclose(np.linalg.norm(r.offsets, axis=1), 0.008)
    np.testing.assert_allclose(
        np.einsum("vi,vi->v", r.offsets, r.axes), 0.0, atol=1e-12
    )
    np.testing.assert_allclose(_blend(source), r.positions)
    ring_normals, _ = _ring_frames(r)
    cosine = np.einsum("vi,vi->v", ring_normals, r.offsets) / (
        np.linalg.norm(ring_normals, axis=1) * 0.008
    )
    assert np.all(cosine > 0.9), "a tube's normals point out from its axis"
    assert source.mesh_json()["strands"] == [0, 33]
    assert source.cooked.pinned[0] == 1 and source.cooked.pinned[1:].sum() == 0

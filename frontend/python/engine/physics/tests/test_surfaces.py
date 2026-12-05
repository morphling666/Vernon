"""Planes, triangle meshes and heightmaps: their cooked triangles and their contacts with convex shapes."""

from __future__ import annotations

import numpy as np
import pytest
from engine.physics.bodies import Scene
from engine.physics.broadphase import validate_static_tree
from engine.physics.surfaces import (
    heightmap_triangles,
    mesh_triangles,
    triangle_rows,
)
from engine.physics.template import ShapeKind
from scipy.spatial import ConvexHull
from test_narrowphase import _body, _check_points, _run, _sorted_rows

CORNERS = ((-0.2, -0.3), (0.2, -0.3), (0.2, 0.3), (-0.2, 0.3))
CUBE_POSITIONS = [
    [x, y, z] for z in (-0.5, 0.5) for y in (-0.5, 0.5) for x in (-0.5, 0.5)
]
# Two triangles per face, ccw about the outward normal.
CUBE_TRIANGLES = [
    [0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4],
    [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5],
]  # fmt: skip


def _support_area(points) -> float:
    """The area of the points' hull in the xy plane."""
    return float(ConvexHull(points[:, 0:2]).volume)


def test_a_flat_heightmap_has_active_borders_only():
    corners, active = heightmap_triangles(np.zeros((3, 4)), (0.5, 0.25))
    assert corners.shape == (2 * 2 * 3, 3, 3)
    normals = np.cross(
        corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]
    )
    assert np.all(normals[:, 2] > 0.0)
    np.testing.assert_allclose(
        corners[:, :, 0:2].min(axis=(0, 1)), [-0.75, -0.25]
    )
    # Triangle 0 of the first cell borders the grid below and left of it, and its diagonal is interior.
    assert active[0] == 0b101
    assert active[1] == 0b000
    interior = active[2 * (1 * 3 + 1)]
    assert interior == 0b000


def test_a_ridge_is_active_and_a_valley_is_not():
    ridge = np.array([[0.0, 1.0, 0.0]] * 3)
    _, ridge_active = heightmap_triangles(ridge, (1.0, 1.0))
    _, valley_active = heightmap_triangles(-ridge, (1.0, 1.0))
    # Edge 2 of the first cell's triangle 1 runs along y on the middle column, the ridge's crest.
    assert ridge_active[1] & 0b100
    assert not valley_active[1] & 0b100


def test_a_cube_mesh_is_active_on_its_edges_only():
    corners, active = mesh_triangles(CUBE_POSITIONS, CUBE_TRIANGLES)
    normals = np.cross(
        corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]
    )
    centers = corners.mean(axis=1)
    assert np.all(np.einsum("ij,ij->i", normals, centers) > 0.0)
    # Each triangle has two cube edges and one face diagonal.
    assert np.all([bin(int(bits)).count("1") == 2 for bits in active])
    geometry, kept = triangle_rows(corners)
    assert kept.size == 12
    np.testing.assert_allclose(geometry[:, 3:6], corners[:, 0])


@pytest.mark.parametrize("tilt", [0.0, -np.arcsin(0.6)])
def test_a_box_rests_on_a_plane_at_its_face_corners(tilt):
    """A box turned about x by `tilt` rests 0.01 into a plane turned the same way, through (0.5, 0, 0)."""
    scene = Scene(1)
    c, s = np.cos(tilt), np.sin(tilt)
    frame = np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
    normal = frame[:, 2]
    point = np.array([0.5, 0.0, 0.0])
    rotation = (np.cos(tilt / 2.0), np.sin(tilt / 2.0), 0.0, 0.0)
    box = scene.attach_shape(
        _body(scene, 0, point + 0.49 * normal, rotation),
        ShapeKind.BOX,
        [0.2, 0.3, 0.5],
    )
    plane = scene.attach_plane(0, normal, point)
    manifolds = _run(scene)
    key = (scene.shapes.row(box), scene.shapes.row(plane))
    assert set(manifolds) == {key}
    found_normal, points = manifolds[key]
    _check_points(found_normal, points)
    np.testing.assert_allclose(found_normal, normal, atol=1e-12)
    local = (points[:, 0:3] - point) @ frame
    expected = [[x, y, -0.01] for x, y in CORNERS]
    np.testing.assert_allclose(
        _sorted_rows(local), _sorted_rows(expected), atol=1e-12
    )
    np.testing.assert_allclose(points[:, 6], -0.01, atol=1e-12)


def _one_manifold(scene: Scene, a) -> tuple[int, np.ndarray, np.ndarray]:
    manifolds = _run(scene)
    assert len(manifolds) == 1, manifolds.keys()
    (row, leaf), (normal, points) = next(iter(manifolds.items()))
    assert row == scene.shapes.row(a)
    return scene.static_owner(leaf), normal, points


def _check_resting(normal, points, center, floor: float) -> None:
    """One flat manifold 0.01 deep under a 0.4 by 0.6 box face centered on `center`, spread over most of it."""
    _check_points(normal, points)
    np.testing.assert_allclose(normal, [0.0, 0.0, 1.0], atol=1e-12)
    np.testing.assert_allclose(points[:, 6], -0.01, atol=1e-12)
    np.testing.assert_allclose(points[:, 5], floor, atol=1e-12)
    offset = np.abs(points[:, 0:2] - center)
    assert np.all(offset <= [0.2 + 1e-12, 0.3 + 1e-12])
    # The kept points come from the clipped polygons of several triangles; they span at least half the face.
    assert _support_area(points) >= 0.5 * 0.24


def test_a_box_rests_on_a_heightmap_across_its_cells_with_one_manifold():
    scene = Scene(1)
    box = scene.attach_shape(
        _body(scene, 0, (0.05, 0.02, 0.49)), ShapeKind.BOX, [0.2, 0.3, 0.5]
    )
    ground = scene.attach_heightmap(0, np.zeros((21, 21)), (0.25, 0.25))
    owner, normal, points = _one_manifold(scene, box)
    assert owner == scene.shapes.row(ground)
    _check_resting(normal, points, (0.05, 0.02), 0.0)
    scene.validate()


def test_a_box_rests_on_a_mesh_and_a_raised_one_on_its_top():
    scene = Scene(2)
    flat = scene.attach_shape(
        _body(scene, 0, (0.1, 0.0, 0.49)), ShapeKind.BOX, [0.2, 0.3, 0.5]
    )
    quad = [
        [-1.0, -1.0, 0.0],
        [1.0, -1.0, 0.0],
        [1.0, 1.0, 0.0],
        [-1.0, 1.0, 0.0],
    ]
    scene.attach_mesh(0, quad, [[0, 1, 2], [0, 2, 3]])
    top = scene.attach_shape(
        _body(scene, 1, (0.0, 0.0, 1.49)), ShapeKind.BOX, [0.2, 0.3, 0.5]
    )
    scene.attach_mesh(
        1, CUBE_POSITIONS, CUBE_TRIANGLES, position=(0.0, 0.0, 0.5)
    )
    manifolds = _run(scene)
    assert len(manifolds) == 2
    for a, center, floor in ((flat, (0.1, 0.0), 0.0), (top, (0.0, 0.0), 1.0)):
        ((normal, points),) = [
            value
            for (row, _), value in manifolds.items()
            if row == scene.shapes.row(a)
        ]
        _check_resting(normal, points, center, floor)


def test_a_sphere_over_a_flat_edge_takes_the_face_normal():
    """Over the shared diagonal of a flat quad the sphere touches both triangles at one point; the diagonal is
    inactive, so the normal is the face's and the two manifolds merge into one point."""
    scene = Scene(1)
    ball = scene.attach_shape(
        _body(scene, 0, (0.0, 0.0, 0.19)), ShapeKind.SPHERE, [0.2]
    )
    quad = [
        [-1.0, -1.0, 0.0],
        [1.0, -1.0, 0.0],
        [1.0, 1.0, 0.0],
        [-1.0, 1.0, 0.0],
    ]
    scene.attach_mesh(0, quad, [[0, 1, 2], [0, 2, 3]])
    _, normal, points = _one_manifold(scene, ball)
    np.testing.assert_allclose(normal, [0.0, 0.0, 1.0], atol=1e-12)
    np.testing.assert_allclose(
        points, [[0.0, 0.0, -0.01, 0.0, 0.0, 0.0, -0.01]], atol=1e-12
    )


def test_a_sphere_beside_a_cube_edge_takes_the_edge_normal():
    scene = Scene(1)
    ball = scene.attach_shape(
        _body(scene, 0, (0.6, 0.0, 0.6)), ShapeKind.SPHERE, [0.15]
    )
    scene.attach_mesh(0, CUBE_POSITIONS, CUBE_TRIANGLES)
    _, normal, points = _one_manifold(scene, ball)
    diagonal = np.array([1.0, 0.0, 1.0]) / np.sqrt(2.0)
    np.testing.assert_allclose(normal, diagonal, atol=1e-9)
    np.testing.assert_allclose(points[:, 3:6], [[0.5, 0.0, 0.5]], atol=1e-9)
    np.testing.assert_allclose(
        points[:, 6], 0.1 * np.sqrt(2.0) - 0.15, atol=1e-9
    )


def test_surfaces_despawn_and_keep_the_tree_valid():
    scene = Scene(2)
    scene.attach_shape(
        _body(scene, 0, (0.0, 0.0, 0.19)), ShapeKind.SPHERE, [0.2]
    )
    ground = scene.attach_heightmap(0, np.zeros((4, 4)), (0.5, 0.5))
    scene.attach_plane(1)
    scene.attach_mesh(1, CUBE_POSITIONS, CUBE_TRIANGLES)
    scene.write_settings(0.01, 2)
    tree = scene.static_tree()
    rows, worlds, boxes = scene.static_shapes()
    _, _, owners, triangle_worlds, triangle_boxes = scene.surface_triangles()
    leaves = np.concatenate([rows, -2 - np.arange(owners.size)])
    validate_static_tree(
        tree.bounds.to_numpy(),
        tree.links.to_numpy(),
        tree.roots.to_numpy(),
        leaves,
        np.concatenate([boxes, triangle_boxes]),
    )
    assert len(_run(scene)) == 1
    scene.despawn_shape(ground)
    scene.validate()
    assert _run(scene) == {}
    scene.compact()
    scene.validate()
    assert scene.surface_triangles()[2].size == 12

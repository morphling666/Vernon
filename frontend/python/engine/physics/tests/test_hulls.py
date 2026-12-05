"""Convex hulls: their cooking, and their contacts with primitives, planes, mesh triangles and other hulls."""

from __future__ import annotations

import numpy as np
import pytest
from engine.physics.bodies import Scene
from engine.physics.hulls import cook_hull
from engine.physics.narrowphase import FACE
from engine.physics.template import ShapeKind
from test_narrowphase import (
    PRIMITIVES,
    _body,
    _check_points,
    _check_random_pairs,
    _run,
    _sorted_rows,
)

HALF = np.array([0.2, 0.3, 0.5])
BOX_POINTS = (
    np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
    * HALF
)
CORNERS = ((-0.2, -0.3), (0.2, -0.3), (0.2, 0.3), (-0.2, 0.3))


def test_a_cube_with_inner_and_repeated_points_cooks_to_its_six_faces():
    rng = np.random.default_rng(1)
    inner = rng.uniform(-0.9, 0.9, (20, 3)) * HALF
    hull = cook_hull(np.concatenate([BOX_POINTS, inner, BOX_POINTS[:3]]))
    assert hull.points.shape == (8, 3)
    assert np.all(hull.counts == 4)
    expected = np.concatenate([np.eye(3), -np.eye(3)])
    np.testing.assert_allclose(
        _sorted_rows(hull.normals), _sorted_rows(expected), atol=1e-12
    )
    np.testing.assert_allclose(hull.extent, HALF)


def test_a_round_facet_keeps_an_inscribed_polygon():
    angles = np.arange(24) * (2.0 * np.pi / 24)
    ring = np.stack(
        [0.3 * np.cos(angles), 0.3 * np.sin(angles), np.zeros(24)], axis=1
    )
    prism = np.concatenate([ring + [0.0, 0.0, -0.2], ring + [0.0, 0.0, 0.2]])
    hull = cook_hull(prism)
    caps = np.flatnonzero(np.abs(hull.normals[:, 2]) > 0.5)
    assert caps.size == 2
    assert np.all(hull.counts[caps] == FACE)
    # The 24 side quads stay facets of their own.
    assert hull.counts.size == 26


def test_flat_points_are_no_hull():
    with pytest.raises(ValueError):
        cook_hull(
            [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 1.0, 0.0]]
        )


def test_a_box_hull_rests_like_a_box():
    """A box's hull on a box, on a plane and under a box, 0.01 deep, touches at the same four corners a box does."""
    scene = Scene(3)
    hull = scene.add_hull(BOX_POINTS)
    on_box = scene.attach_hull(_body(scene, 0, (0.0, 0.0, 0.49)), hull)
    floor = scene.attach_shape(
        None, ShapeKind.BOX, [1.0, 1.0, 0.5], world=0, position=(0.0, 0.0, -0.5)
    )
    on_plane = scene.attach_hull(_body(scene, 1, (0.0, 0.0, 0.49)), hull)
    plane = scene.attach_plane(1)
    below = scene.attach_hull(None, hull, world=2, position=(0.0, 0.0, -0.5))
    above = scene.attach_shape(
        _body(scene, 2, (0.0, 0.0, 0.49)), ShapeKind.BOX, HALF
    )
    manifolds = _run(scene)
    scene.validate()
    assert len(manifolds) == 3
    expected = [[x, y, -0.01, x, y, 0.0, -0.01] for x, y in CORNERS]
    for a, b in ((on_box, floor), (on_plane, plane), (above, below)):
        normal, points = manifolds[(scene.shapes.row(a), scene.shapes.row(b))]
        _check_points(normal, points)
        np.testing.assert_allclose(normal, [0.0, 0.0, 1.0], atol=1e-9)
        np.testing.assert_allclose(
            _sorted_rows(points), _sorted_rows(expected), atol=1e-9
        )


def test_a_hull_rests_on_a_heightmap_with_one_manifold():
    scene = Scene(1)
    hull = scene.add_hull(BOX_POINTS)
    box = scene.attach_hull(_body(scene, 0, (0.05, 0.02, 0.49)), hull)
    scene.attach_heightmap(0, np.zeros((21, 21)), (0.25, 0.25))
    manifolds = _run(scene)
    assert len(manifolds) == 1
    ((row, _), (normal, points)) = next(iter(manifolds.items()))
    assert row == scene.shapes.row(box)
    _check_points(normal, points)
    np.testing.assert_allclose(normal, [0.0, 0.0, 1.0], atol=1e-12)
    np.testing.assert_allclose(points[:, 6], -0.01, atol=1e-12)


def test_random_hull_pairs_meet_their_certificates():
    _check_random_pairs(
        np.random.default_rng(11),
        120,
        (*PRIMITIVES, ShapeKind.HULL, ShapeKind.HULL),
    )

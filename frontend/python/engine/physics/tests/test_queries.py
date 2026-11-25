"""Scene queries against closed forms for every target kind and query kind, and against a brute force over many."""

from __future__ import annotations

import numpy as np
import pytest
import vernon_dsl as vd
from engine.physics import reference
from engine.physics.bodies import Scene
from engine.physics.broadphase import ALL_PAIRS_LIMIT
from engine.physics.queries import (
    RAY,
    SceneQueries,
    query_hits,
    query_rows,
)
from engine.physics.template import ShapeKind
from engine.physics.tests.test_sdf import box_mesh

IDENTITY = (1.0, 0.0, 0.0, 0.0)
YAW = 0.5
TURNED = (np.cos(YAW / 2), 0.0, 0.0, np.sin(YAW / 2))
BOX_CENTER = np.array([0.1, 0.2, 0.3])
BOX_HALF = np.array([0.3, 0.4, 0.5])
OCTAHEDRON = np.array(
    [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]],
    dtype=np.float64,
)
EVERY = -1


def _body(scene, world, position=(0.0, 0.0, 0.0)):
    return scene.spawn_body(
        world, mass=1.0, inertia=[0.1, 0.1, 0.1], position=position
    )


def _targets(real):
    """One target per world: a dynamic sphere, capsule and cylinder, a static box, plane, mesh, hull and field."""
    scene = Scene(8, real=real, capacity=16)
    rows = {}
    sphere_body = _body(scene, 0)
    rows["sphere"] = scene.attach_shape(sphere_body, ShapeKind.SPHERE, [0.5])
    rows["capsule"] = scene.attach_shape(
        _body(scene, 1), ShapeKind.CAPSULE, [0.2, 0.5]
    )
    rows["box"] = scene.attach_shape(
        None,
        ShapeKind.BOX,
        BOX_HALF,
        world=2,
        position=BOX_CENTER,
        rotation=TURNED,
    )
    rows["cylinder"] = scene.attach_shape(
        _body(scene, 3), ShapeKind.CYLINDER, [0.3, 0.4]
    )
    rows["plane"] = scene.attach_plane(4, point=(0.0, 0.0, 0.1))
    rows["mesh"] = scene.attach_mesh(
        5,
        [
            [-1.0, -1.0, 0.2],
            [1.0, -1.0, 0.2],
            [1.0, 1.0, 0.2],
            [-1.0, 1.0, 0.2],
        ],
        [[0, 1, 2], [0, 2, 3]],
    )
    rows["hull"] = scene.attach_hull(None, scene.add_hull(OCTAHEDRON), world=6)
    field = scene.add_sdf(*box_mesh(np.array([0.3, 0.2, 0.1])), resolution=16)
    rows["field"] = scene.attach_sdf(None, field, world=7)
    rows = {name: scene.shapes.row(handle) for name, handle in rows.items()}
    return scene, rows, scene.bodies.row(sphere_body)


def _answer(scene, queries, hierarchy=None):
    """Each query (world, kind, size, origin, rotation, direction, distance, mask, body, articulation) answered as
    (shape row, triangle, distance, point, normal)."""
    count = len(queries)
    geometry = np.zeros((count, 10))
    casts = np.zeros((count, 4))
    filters = np.zeros((count, 3), dtype=np.int32)
    worlds = np.zeros(count, dtype=np.int32)
    kinds = np.zeros(count, dtype=np.int32)
    for i, query in enumerate(queries):
        world, kind, size, origin, rotation, direction, distance = query[:7]
        rule = query[7] if len(query) > 7 else (EVERY, -1, -1)
        worlds[i] = world
        kinds[i] = kind
        geometry[i, 0 : len(size)] = size
        geometry[i, 3:6] = origin
        geometry[i, 6:10] = np.asarray(rotation) / np.linalg.norm(rotation)
        casts[i, 0:3] = direction
        casts[i, 3] = distance
        filters[i] = rule
    batch = query_rows(scene.real, worlds, kinds, geometry, casts, filters)
    hits = query_hits(scene.real, count)
    scene.write_settings(0.01, 1)
    SceneQueries.for_scene(scene, hierarchy)(
        *scene.query_arguments(batch, hits)
    )
    return hits.rows.to_numpy(), hits.values.to_numpy().astype(np.float64)


def _unit(x):
    x = np.asarray(x, dtype=np.float64)
    return x / np.linalg.norm(x)


def _box_face(origin, direction):
    """Where a ray enters the turned box, and the face's normal, by the slab test in the box's frame."""
    rotation = reference.quaternion_matrix(np.array(TURNED))
    o = rotation.T @ (np.asarray(origin) - BOX_CENTER)
    d = rotation.T @ direction
    near = np.minimum((-BOX_HALF - o) / d, (BOX_HALF - o) / d)
    far = np.maximum((-BOX_HALF - o) / d, (BOX_HALF - o) / d)
    assert near.max() <= far.min()
    axis = int(np.argmax(near))
    normal = np.zeros(3)
    normal[axis] = -np.sign(d[axis])
    return near[axis], rotation @ normal


def _tolerance(real):
    return 1e-9 if real == vd.f64 else 2e-5


@pytest.mark.parametrize("real", [vd.f32, vd.f64])
def test_rays_meet_every_shape_kind_where_the_closed_forms_do(real):
    scene, rows, _ = _targets(real)
    side = _unit([1.0, 0.02, 0.01])
    box_t, box_normal = _box_face((-3.0, 0.2, 0.3), side)
    slant = _unit([0.3, 0.0, -1.0])
    down = np.array([0.0, 0.0, -1.0])
    cases = [
        # world, origin, direction, row, distance, normal
        (0, (-2.0, 0.1, 0.0), (1.0, 0.0, 0.0), "sphere", 2.0 - np.sqrt(0.24), _unit([-np.sqrt(0.24), 0.1, 0.0])),
        (1, (0.0, -2.0, 0.3), (0.0, 1.0, 0.0), "capsule", 1.8, (0.0, -1.0, 0.0)),
        (1, (0.1, 0.0, 3.0), down, "capsule", 3.0 - 0.5 - np.sqrt(0.04 - 0.01), _unit([0.1, 0.0, np.sqrt(0.03)])),
        (2, (0.1, 0.2, 3.0), down, "box", 2.2, (0.0, 0.0, 1.0)),
        (2, (-3.0, 0.2, 0.3), side, "box", box_t, box_normal),
        (3, (0.0, 0.0, 3.0), down, "cylinder", 2.6, (0.0, 0.0, 1.0)),
        (3, (2.0, 0.0, 0.0), (-1.0, 0.0, 0.0), "cylinder", 1.7, (1.0, 0.0, 0.0)),
        (4, (1.0, 2.0, 3.0), slant, "plane", 2.9 * np.sqrt(1.09), (0.0, 0.0, 1.0)),
        (5, (0.3, 0.4, 2.0), down, "mesh", 1.8, (0.0, 0.0, 1.0)),
        (5, (0.3, 0.4, -1.0), (0.0, 0.0, 1.0), "mesh", 1.2, (0.0, 0.0, -1.0)),
        (6, (0.1, 0.2, 3.0), down, "hull", 2.3, _unit([1.0, 1.0, 1.0])),
        (7, (0.05, 0.05, 2.0), down, "field", 1.9, (0.0, 0.0, 1.0)),
        # from inside, at distance 0 against the direction
        (0, (0.1, 0.0, 0.0), (1.0, 0.0, 0.0), "sphere", 0.0, (-1.0, 0.0, 0.0)),
        (4, (5.0, 5.0, -1.0), slant, "plane", 0.0, -slant),
    ]  # fmt: skip
    found, values = _answer(
        scene,
        [
            (world, RAY, (), origin, IDENTITY, direction, 10.0)
            for world, origin, direction, *_ in cases
        ],
    )
    for i, (world, origin, direction, name, distance, normal) in enumerate(
        cases
    ):
        tolerance = 2e-3 if name == "field" else 10 * _tolerance(real) + 1e-6
        assert found[i, 0] == rows[name], (i, name)
        assert (found[i, 1] >= 0) == (name == "mesh"), (i, name)
        np.testing.assert_allclose(values[i, 0], distance, atol=tolerance)
        np.testing.assert_allclose(
            values[i, 1:4],
            np.asarray(origin) + values[i, 0] * np.asarray(direction),
            atol=tolerance,
        )
        np.testing.assert_allclose(values[i, 4:7], normal, atol=tolerance)


@pytest.mark.parametrize("real", [vd.f32, vd.f64])
def test_casts_stop_at_the_first_touch(real):
    scene, rows, _ = _targets(real)
    down = np.array([0.0, 0.0, -1.0])
    tilt = (np.cos(np.pi / 8), np.sin(np.pi / 8), 0.0, 0.0)
    sphere, capsule, box = (
        int(ShapeKind.SPHERE),
        int(ShapeKind.CAPSULE),
        int(ShapeKind.BOX),
    )
    cases = [
        # world, kind, size, origin, rotation, direction, row, distance, normal
        (2, sphere, [0.1], (0.1, 0.2, 3.0), IDENTITY, down, "box", 2.1, (0.0, 0.0, 1.0)),
        (4, box, [0.1, 0.1, 0.1], (0.0, 0.0, 1.0), tilt, down, "plane", 0.9 - 0.1 * np.sqrt(2.0), (0.0, 0.0, 1.0)),
        (2, capsule, [0.05, 0.2], (0.1, 0.2, 2.0), IDENTITY, down, "box", 0.95, (0.0, 0.0, 1.0)),
        (2, box, [0.1, 0.1, 0.1], (0.1, 0.2, 2.0), TURNED, down, "box", 1.1, (0.0, 0.0, 1.0)),
        (0, sphere, [0.2], (-2.0, 0.0, 0.0), IDENTITY, (1.0, 0.0, 0.0), "sphere", 1.3, (-1.0, 0.0, 0.0)),
        (1, box, [0.1, 0.1, 0.1], (0.0, -2.0, 0.0), IDENTITY, (0.0, 1.0, 0.0), "capsule", 1.7, (0.0, -1.0, 0.0)),
        (3, box, [0.1, 0.1, 0.1], (0.0, 0.0, 2.0), IDENTITY, down, "cylinder", 1.5, (0.0, 0.0, 1.0)),
        (5, sphere, [0.1], (0.3, 0.4, 2.0), IDENTITY, down, "mesh", 1.7, (0.0, 0.0, 1.0)),
        (6, sphere, [0.1], (0.1, 0.2, 3.0), IDENTITY, down, "hull", 2.3 - 0.1 * np.sqrt(3.0), _unit([1.0, 1.0, 1.0])),
        (7, sphere, [0.1], (0.05, 0.05, 2.0), IDENTITY, down, "field", 1.8, (0.0, 0.0, 1.0)),
    ]  # fmt: skip
    found, values = _answer(scene, [case[:6] + (10.0,) for case in cases])
    for i, case in enumerate(cases):
        name, distance, normal = case[6:]
        tolerance = 2e-3 if name == "field" else 1e-4
        assert found[i, 0] == rows[name], (i, name)
        np.testing.assert_allclose(values[i, 0], distance, atol=tolerance)
        np.testing.assert_allclose(values[i, 4:7], normal, atol=tolerance)
        # the point lies on the target where the moved query touches it
        center = np.asarray(case[3]) + values[i, 0] * np.asarray(case[5])
        if case[1] == sphere:
            np.testing.assert_allclose(
                values[i, 1:4],
                center - case[2][0] * np.asarray(normal),
                atol=tolerance,
            )


def test_overlap_filter_and_miss():
    scene, rows, sphere_body = _targets(vd.f64)
    sphere = int(ShapeKind.SPHERE)
    at = (0.6, 0.0, 0.0)
    still = (0.0, 0.0, 0.0)
    found, values = _answer(
        scene,
        [
            (0, sphere, [0.2], at, IDENTITY, still, 0.0),
            (0, sphere, [0.05], at, IDENTITY, still, 0.0),
            (0, RAY, (), (-2.0, 0.0, 0.0), IDENTITY, (1.0, 0.0, 0.0), 10.0, (2, -1, -1)),
            (0, RAY, (), (-2.0, 0.0, 0.0), IDENTITY, (1.0, 0.0, 0.0), 10.0, (EVERY, sphere_body, -1)),
            (0, RAY, (), (-2.0, 0.0, 0.0), IDENTITY, (1.0, 0.0, 0.0), 1.0),
            (0, RAY, (), (-2.0, 0.0, 0.0), IDENTITY, (1.0, 0.0, 0.0), 1.5),
        ],
    )  # fmt: skip
    assert found[0, 0] == rows["sphere"] and values[0, 0] == 0.0
    np.testing.assert_array_equal(found[1:5, 0], -1)
    np.testing.assert_allclose(values[4, 0], 1.0)
    assert found[5, 0] == rows["sphere"]
    np.testing.assert_allclose(values[5, 0], 1.5)


@pytest.mark.parametrize("hierarchy", [False, True])
def test_the_nearest_of_many_shapes_is_found(hierarchy):
    rng = np.random.default_rng(7)
    scene = Scene(2, real=vd.f64, capacity=64)
    centers, radii, shape_rows = [], [], []
    for world, count in ((0, ALL_PAIRS_LIMIT + 70), (1, 40)):
        for k in range(count):
            center = rng.uniform(-3.0, 3.0, 3)
            radius = rng.uniform(0.05, 0.3)
            body = None if k % 9 == 0 else _body(scene, world, center)
            handle = scene.attach_shape(
                body,
                ShapeKind.SPHERE,
                [radius],
                world=world,
                position=center if body is None else (0.0, 0.0, 0.0),
            )
            centers.append((world, center))
            radii.append(radius)
            shape_rows.append(scene.shapes.row(handle))
    assert np.any(scene.dynamic_shape_counts() > ALL_PAIRS_LIMIT)
    queries = []
    for k in range(200):
        world = int(rng.integers(2))
        origin = rng.uniform(-4.0, 4.0, 3)
        direction = rng.normal(size=3)
        if k % 2 == 0:
            # half aim near a shape of their world, so that they meet several on the way
            target = [c for w, c in centers if w == world]
            direction = target[int(rng.integers(len(target)))] - origin
            direction += rng.normal(scale=0.1, size=3)
        queries.append(
            (world, RAY, (), origin, IDENTITY, _unit(direction), 8.0)
        )
    found, values = _answer(scene, queries, hierarchy)
    hits = 0
    for i, (world, _, _, origin, _, direction, limit) in enumerate(queries):
        best, best_row = limit, -1
        for (w, center), radius, row in zip(
            centers, radii, shape_rows, strict=True
        ):
            if w != world:
                continue
            o = origin - center
            b, c = o @ direction, o @ o - radius * radius
            if c <= 0.0:
                t = 0.0
            elif b < 0.0 and b * b - c >= 0.0:
                t = -b - np.sqrt(b * b - c)
            else:
                continue
            if t < best or best_row < 0 and t <= best:
                best, best_row = t, row
        assert found[i, 0] == best_row, i
        np.testing.assert_allclose(values[i, 0], best, atol=1e-9)
        hits += best_row >= 0
    assert hits > 60

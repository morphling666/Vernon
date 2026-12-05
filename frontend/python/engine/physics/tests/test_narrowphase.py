"""Contact manifolds of candidate pairs: closed cases by hand, random pairs against support-function certificates."""

from __future__ import annotations

import numpy as np
from engine.physics.bodies import Scene
from engine.physics.kernels import MARGIN_SPEED
from engine.physics.template import ShapeKind
from scipy.optimize import minimize

DT = 0.01
SUBSTEPS = 2
MAX_DISTANCE = MARGIN_SPEED * DT / SUBSTEPS
TOLERANCE = 1e-6


def _body(scene: Scene, world: int, position, rotation=(1.0, 0.0, 0.0, 0.0)):
    return scene.spawn_body(
        world,
        mass=1.0,
        inertia=[0.1, 0.1, 0.1],
        position=position,
        rotation=rotation,
    )


def _run(scene: Scene) -> dict:
    """Per candidate pair (shape row A, shape row B): its normal and points."""
    scene.write_settings(DT, SUBSTEPS)
    scene.broadphase()(*scene.broadphase_arguments())
    scene.narrowphase()(*scene.narrowphase_arguments())
    return {
        (a, b): (normal, points)
        for a, b, normal, points in scene.contact_manifolds()
    }


def _single(manifolds: dict, a: int, b: int):
    assert set(manifolds) == {(a, b)}, manifolds.keys()
    return manifolds[(a, b)]


def _check_points(normal, points) -> None:
    """A unit normal, and witnesses one distance apart along it; the deepest point of a penetrating pair has its
    witnesses from GJK on the cleared pair, so that holds to EPA's accuracy."""
    np.testing.assert_allclose(np.linalg.norm(normal), 1.0, atol=1e-12)
    np.testing.assert_allclose(
        points[:, 3:6], points[:, 0:3] - points[:, 6:7] * normal, atol=TOLERANCE
    )


def _sorted_rows(points) -> np.ndarray:
    rounded = np.round(np.asarray(points), 6) + 0.0
    return rounded[np.lexsort(rounded.T[::-1])]


def test_spheres_and_capsules_take_their_closed_forms():
    scene = Scene(4)
    a = scene.attach_shape(
        _body(scene, 0, (0.0, 0.0, 0.5)), ShapeKind.SPHERE, [0.3]
    )
    b = scene.attach_shape(
        _body(scene, 0, (0.0, 0.0, 0.0)), ShapeKind.SPHERE, [0.25]
    )
    # A capsule lying along x above a sphere, and two capsules crossing at right angles.
    turn = (np.cos(np.pi / 4), 0.0, np.sin(np.pi / 4), 0.0)
    c = scene.attach_shape(
        _body(scene, 1, (0.1, 0.0, 0.3), turn), ShapeKind.CAPSULE, [0.1, 0.4]
    )
    d = scene.attach_shape(None, ShapeKind.SPHERE, [0.22], world=1)
    e = scene.attach_shape(
        _body(scene, 2, (0.0, 0.0, 0.18), turn), ShapeKind.CAPSULE, [0.1, 0.4]
    )
    across = (np.cos(np.pi / 4), np.sin(np.pi / 4), 0.0, 0.0)
    f = scene.attach_shape(
        None, ShapeKind.CAPSULE, [0.1, 0.4], world=2, rotation=across
    )
    rows = [scene.shapes.row(shape) for shape in (a, b, c, d, e, f)]
    manifolds = _run(scene)
    assert len(manifolds) == 3

    normal, points = manifolds[(rows[0], rows[1])]
    np.testing.assert_allclose(normal, [0.0, 0.0, 1.0], atol=1e-12)
    np.testing.assert_allclose(
        points, [[0.0, 0.0, 0.2, 0.0, 0.0, 0.25, -0.05]], atol=1e-12
    )

    normal, points = manifolds[(rows[2], rows[3])]
    np.testing.assert_allclose(normal, [0.0, 0.0, 1.0], atol=1e-12)
    np.testing.assert_allclose(
        points, [[0.0, 0.0, 0.2, 0.0, 0.0, 0.22, -0.02]], atol=1e-12
    )

    # crossing axes touch at one point only
    normal, points = manifolds[(rows[4], rows[5])]
    np.testing.assert_allclose(normal, [0.0, 0.0, 1.0], atol=1e-12)
    np.testing.assert_allclose(
        points, [[0.0, 0.0, 0.08, 0.0, 0.0, 0.1, -0.02]], atol=1e-12
    )


def test_parallel_capsules_touch_along_their_overlap():
    scene = Scene(1)
    turn = (np.cos(np.pi / 4), 0.0, np.sin(np.pi / 4), 0.0)
    a = scene.attach_shape(
        _body(scene, 0, (0.6, 0.0, 0.18), turn), ShapeKind.CAPSULE, [0.1, 0.4]
    )
    b = scene.attach_shape(
        None, ShapeKind.CAPSULE, [0.1, 0.4], world=0, rotation=turn
    )
    normal, points = _single(
        _run(scene), scene.shapes.row(a), scene.shapes.row(b)
    )
    np.testing.assert_allclose(normal, [0.0, 0.0, 1.0], atol=1e-12)
    expected = [[x, 0.0, 0.08, x, 0.0, 0.1, -0.02] for x in (0.2, 0.4)]
    np.testing.assert_allclose(
        _sorted_rows(points), _sorted_rows(expected), atol=1e-12
    )


def test_coincident_spheres_separate_along_x():
    scene = Scene(1)
    a = scene.attach_shape(
        _body(scene, 0, (0.0, 0.0, 0.0)), ShapeKind.SPHERE, [0.3]
    )
    b = scene.attach_shape(None, ShapeKind.SPHERE, [0.2], world=0)
    normal, points = _single(
        _run(scene), scene.shapes.row(a), scene.shapes.row(b)
    )
    np.testing.assert_allclose(normal, [1.0, 0.0, 0.0])
    np.testing.assert_allclose(
        points, [[-0.3, 0.0, 0.0, 0.2, 0.0, 0.0, -0.5]], atol=1e-12
    )


def test_resting_shapes_touch_at_their_face_corners():
    """A box, a standing and a lying cylinder and a lying capsule 0.01 into a floor box, and a box 0.02 above it."""
    scene = Scene(5)
    lying = (np.cos(np.pi / 4), np.sin(np.pi / 4), 0.0, 0.0)
    shapes = [
        (
            ShapeKind.BOX,
            [0.2, 0.3, 0.5],
            (0.0, 0.0, 0.49),
            (1.0, 0.0, 0.0, 0.0),
        ),
        (
            ShapeKind.CYLINDER,
            [0.2, 0.3],
            (0.0, 0.0, 0.29),
            (1.0, 0.0, 0.0, 0.0),
        ),
        (ShapeKind.CYLINDER, [0.2, 0.3], (0.0, 0.0, 0.19), lying),
        (ShapeKind.CAPSULE, [0.1, 0.3], (0.0, 0.0, 0.09), lying),
        (
            ShapeKind.BOX,
            [0.2, 0.3, 0.5],
            (0.0, 0.0, 0.52),
            (1.0, 0.0, 0.0, 0.0),
        ),
    ]
    expected = [
        [
            [x, y, -0.01, x, y, 0.0, -0.01]
            for x, y in ((-0.2, -0.3), (0.2, -0.3), (0.2, 0.3), (-0.2, 0.3))
        ],
        [
            [x, y, -0.01, x, y, 0.0, -0.01]
            for x, y in ((0.2, 0.0), (-0.2, 0.0), (0.0, 0.2), (0.0, -0.2))
        ],
        [[0.0, y, -0.01, 0.0, y, 0.0, -0.01] for y in (-0.3, 0.3)],
        [[0.0, y, -0.01, 0.0, y, 0.0, -0.01] for y in (-0.3, 0.3)],
        [
            [x, y, 0.02, x, y, 0.0, 0.02]
            for x, y in ((-0.2, -0.3), (0.2, -0.3), (0.2, 0.3), (-0.2, 0.3))
        ],
    ]
    rows = []
    for world, (kind, size, position, rotation) in enumerate(shapes):
        top = scene.attach_shape(
            _body(scene, world, position, rotation), kind, size
        )
        floor = scene.attach_shape(
            None,
            ShapeKind.BOX,
            [1.0, 1.0, 0.5],
            world=world,
            position=(0.0, 0.0, -0.5),
        )
        rows.append((scene.shapes.row(top), scene.shapes.row(floor)))
    manifolds = _run(scene)
    assert set(manifolds) == set(rows)
    for pair, points in zip(rows, expected, strict=True):
        normal, found = manifolds[pair]
        _check_points(normal, found)
        np.testing.assert_allclose(normal, [0.0, 0.0, 1.0], atol=1e-9)
        np.testing.assert_allclose(
            _sorted_rows(found), _sorted_rows(np.array(points)), atol=1e-9
        )


def test_pairs_past_the_margin_have_no_points():
    scene = Scene(2)
    scene.attach_shape(
        _body(scene, 0, (0.0, 0.0, 0.5 + MAX_DISTANCE + 0.01)),
        ShapeKind.BOX,
        [0.2, 0.2, 0.5],
    )
    scene.attach_shape(
        None, ShapeKind.BOX, [1.0, 1.0, 0.5], world=0, position=(0.0, 0.0, -0.5)
    )
    scene.attach_shape(
        _body(scene, 1, (0.0, 0.0, 0.0)), ShapeKind.SPHERE, [0.2]
    )
    scene.attach_shape(
        None,
        ShapeKind.CAPSULE,
        [0.1, 0.3],
        world=1,
        position=(0.0, 0.3 + MAX_DISTANCE + 0.01, 0.0),
    )
    assert _run(scene) == {}


# ---- random pairs against certificates -------------------------------------------------------------------------------


def _matrices(q: np.ndarray) -> np.ndarray:
    w, x, y, z = (q[..., k] for k in range(4))
    s = 2.0 / np.einsum("...i,...i->...", q, q)
    return np.stack(
        [
            np.stack(
                [
                    1 - s * (y * y + z * z),
                    s * (x * y - w * z),
                    s * (x * z + w * y),
                ],
                -1,
            ),
            np.stack(
                [
                    s * (x * y + w * z),
                    1 - s * (x * x + z * z),
                    s * (y * z - w * x),
                ],
                -1,
            ),
            np.stack(
                [
                    s * (x * z - w * y),
                    s * (y * z + w * x),
                    1 - s * (x * x + y * y),
                ],
                -1,
            ),
        ],
        -2,
    )


def _world_shapes(scene: Scene) -> dict:
    """Per live shape row its kind, size, world rotation, center and hull (None but for a hull)."""
    storages = {
        name: storage.to_numpy()
        for name, storage in scene.shapes.storages.items()
    }
    q = scene.bodies.storages["q"].to_numpy()
    shapes = {}
    for handle in scene.shapes.handles():
        row = scene.shapes.row(handle)
        geometry = storages["geometry"][row]
        rotation = _matrices(geometry[6:10])
        center = geometry[3:6]
        body = storages["body"][row]
        if body >= 0:
            body_rotation = _matrices(q[body, 0:4])
            center = q[body, 4:7] + body_rotation @ center
            rotation = body_rotation @ rotation
        kind = int(storages["kind"][row])
        hull = (
            scene.hull(int(storages["hull"][row]))
            if kind == ShapeKind.HULL
            else None
        )
        shapes[row] = (kind, geometry[0:3], rotation, center, hull)
    return shapes


def _support(shape, directions: np.ndarray) -> np.ndarray:
    """The support function of the whole shape, margin included, along each row of `directions`."""
    kind, size, rotation, center, hull = shape
    local = directions @ rotation
    value = directions @ center
    length = np.linalg.norm(directions, axis=-1)
    if kind == ShapeKind.HULL:
        return value + (local @ hull.points.T).max(axis=-1)
    if kind == ShapeKind.SPHERE:
        return value + size[0] * length
    if kind == ShapeKind.CAPSULE:
        return value + size[1] * np.abs(local[..., 2]) + size[0] * length
    if kind == ShapeKind.BOX:
        return value + np.abs(local) @ size
    return (
        value
        + size[0] * np.linalg.norm(local[..., 0:2], axis=-1)
        + size[1] * np.abs(local[..., 2])
    )


def _signed_distance(shape, points: np.ndarray) -> np.ndarray:
    """The signed distance to the shape, but only a lower bound for a hull outside it, which is enough to tell
    inside."""
    kind, size, rotation, center, hull = shape
    local = (points - center) @ rotation
    if kind == ShapeKind.HULL:
        offsets = np.einsum(
            "fi,fi->f", hull.normals, hull.points[hull.facets[:, 0]]
        )
        return (local @ hull.normals.T - offsets).max(axis=-1)
    if kind == ShapeKind.SPHERE:
        return np.linalg.norm(local, axis=-1) - size[0]
    if kind == ShapeKind.CAPSULE:
        along = np.clip(local[..., 2], -size[1], size[1])
        offset = local - np.stack(
            [np.zeros_like(along), np.zeros_like(along), along], -1
        )
        return np.linalg.norm(offset, axis=-1) - size[0]
    if kind == ShapeKind.BOX:
        d = np.abs(local) - size
    else:
        d = np.stack(
            [
                np.linalg.norm(local[..., 0:2], axis=-1) - size[0],
                np.abs(local[..., 2]) - size[1],
            ],
            -1,
        )
    return np.minimum(d.max(axis=-1), 0.0) + np.linalg.norm(
        np.maximum(d, 0.0), axis=-1
    )


def _gap(a, b, directions: np.ndarray) -> np.ndarray:
    """How far apart A and B are along each unit direction from B toward A: A's lowest point less B's highest."""
    return -_support(a, -directions) - _support(b, directions)


def _sphere_directions(count: int) -> np.ndarray:
    i = np.arange(count) + 0.5
    polar = np.arccos(1.0 - 2.0 * i / count)
    azimuth = np.pi * (1.0 + 5.0**0.5) * i
    return np.stack(
        [
            np.cos(azimuth) * np.sin(polar),
            np.sin(azimuth) * np.sin(polar),
            np.cos(polar),
        ],
        -1,
    )


def _best_gap(a, b, starts: np.ndarray) -> float:
    """The signed distance of A and B, the largest gap over unit directions, refined from the best `starts`."""

    def negative(x):
        return -float(_gap(a, b, (x / np.linalg.norm(x))[None])[0])

    best = max(-negative(start) for start in starts)
    for start in starts:
        found = minimize(
            negative,
            start,
            method="Nelder-Mead",
            options={"xatol": 1e-10, "fatol": 1e-12},
        )
        best = max(best, -found.fun)
    return best


PRIMITIVES = (
    ShapeKind.SPHERE,
    ShapeKind.CAPSULE,
    ShapeKind.BOX,
    ShapeKind.CYLINDER,
)


def _random_hull(scene: Scene, rng) -> int:
    points = rng.normal(size=(int(rng.integers(5, 24)), 3)) * rng.uniform(
        0.05, 0.3, 3
    )
    return scene.add_hull(points)


def _random_pair(scene: Scene, rng, world: int, kinds=PRIMITIVES):
    picked = [kinds[i] for i in rng.integers(len(kinds), size=2)]
    sizes = {
        ShapeKind.SPHERE: lambda: [rng.uniform(0.05, 0.3)],
        ShapeKind.CAPSULE: lambda: rng.uniform(0.05, 0.3, 2),
        ShapeKind.CYLINDER: lambda: rng.uniform(0.05, 0.3, 2),
        ShapeKind.BOX: lambda: rng.uniform(0.05, 0.3, 3),
        ShapeKind.HULL: lambda: _random_hull(scene, rng),
    }
    a_size = sizes[picked[0]]()
    b_size = sizes[picked[1]]()

    def attach(body, kind, size, **pose):
        if kind == ShapeKind.HULL:
            return scene.attach_hull(body, size, **pose)
        return scene.attach_shape(body, kind, size, **pose)

    def reach(kind, size) -> float:
        return float(
            np.linalg.norm(
                scene.hull(size).extent if kind == ShapeKind.HULL else size
            )
        )

    a_body = _body(scene, world, rng.uniform(-0.1, 0.1, 3), rng.normal(size=4))
    a = attach(a_body, picked[0], a_size, rotation=rng.normal(size=4))
    offset = rng.normal(size=3)
    offset *= (
        rng.uniform(0.2, 1.0)
        * (reach(picked[0], a_size) + reach(picked[1], b_size))
        / np.linalg.norm(offset)
    )
    if rng.random() < 0.5:
        b = attach(
            None,
            picked[1],
            b_size,
            world=world,
            position=offset,
            rotation=rng.normal(size=4),
        )
    else:
        b_body = _body(scene, world, offset, rng.normal(size=4))
        b = attach(b_body, picked[1], b_size, rotation=rng.normal(size=4))
    return a, b


def test_random_pairs_meet_their_certificates():
    _check_random_pairs(np.random.default_rng(7), 160, PRIMITIVES)


def _check_random_pairs(rng, count: int, kinds) -> None:
    """For every pair the deepest point's distance is the gap along the normal, which is the largest gap over all
    directions; every point is no shallower than that gap and its witnesses lie in their shapes. Pairs whose signed
    distance is clearly past the margin have no points, clearly within it have some."""
    scene = Scene(count, capacity=2 * count, pair_capacity=2 * count)
    pairs = [_random_pair(scene, rng, world, kinds) for world in range(count)]
    manifolds = _run(scene)
    shapes = _world_shapes(scene)
    directions = _sphere_directions(4000)
    checked = 0
    for a_handle, b_handle in pairs:
        key = (scene.shapes.row(a_handle), scene.shapes.row(b_handle))
        a, b = shapes[key[0]], shapes[key[1]]
        gaps = _gap(a, b, directions)
        best = _best_gap(a, b, directions[np.argsort(gaps)[-3:]])
        if key not in manifolds:
            assert best > MAX_DISTANCE - 1e-6, (key, best)
            continue
        assert best < MAX_DISTANCE + 1e-6, (key, best)
        normal, points = manifolds[key]
        _check_points(normal, points)
        assert 1 <= len(points) <= 4
        along = float(_gap(a, b, normal[None])[0])
        assert abs(points[:, 6].min() - along) <= TOLERANCE, (
            key,
            points[:, 6].min(),
            along,
        )
        assert along >= best - TOLERANCE, (key, along, best)
        assert np.all(points[:, 6] >= along - TOLERANCE), key
        assert np.all(points[:, 6] <= MAX_DISTANCE + 1e-12), key
        # Segments up to a sine of 0.1 apart count as parallel, so a clipped point on one may lie a little off the
        # other's axis and its witness a little outside a capsule.
        segments = {a[0], b[0]} <= {ShapeKind.CAPSULE, ShapeKind.CYLINDER}
        inside = 1e-3 if segments else TOLERANCE
        assert np.all(_signed_distance(a, points[:, 0:3]) <= inside), key
        assert np.all(_signed_distance(b, points[:, 3:6]) <= inside), key
        checked += 1
    assert checked > count // 2


def test_the_same_pairs_give_the_same_contacts():
    rng = np.random.default_rng(3)
    scene = Scene(24, capacity=64, pair_capacity=64)
    for world in range(24):
        _random_pair(scene, rng, world)
    first = _run(scene)
    second = _run(scene)
    assert first.keys() == second.keys()
    for key, (normal, points) in first.items():
        np.testing.assert_array_equal(normal, second[key][0])
        np.testing.assert_array_equal(points, second[key][1])

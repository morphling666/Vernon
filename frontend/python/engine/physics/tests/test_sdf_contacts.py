"""SDF pairs' points: a field's surface points against the other shape and the other's points against the field,
kept per normal bin, against analytic contacts; then a field shape coming to rest as its primitive does."""

from __future__ import annotations

from functools import cache

import numpy as np
import pytest
import vernon_dsl as vd
from engine.physics.bodies import SDF_PAIR_CAPACITY, Scene
from engine.physics.islands import ContactStep
from engine.physics.kernels import MARGIN_SPEED
from engine.physics.narrowphase import POINT_NORMAL
from engine.physics.sdf import SdfShape, cook_sdf_shape
from engine.physics.template import ShapeKind
from test_sdf import box_mesh, torus_mesh

DT = 0.01
SUBSTEPS = 2
LIMIT = MARGIN_SPEED * DT / SUBSTEPS
HALF = np.array([0.5, 0.4, 0.1])
RESOLUTION = 32
REALS = [vd.f64, vd.f32]


@cache
def _box() -> SdfShape:
    return cook_sdf_shape(*box_mesh(HALF), resolution=RESOLUTION)


@cache
def _torus() -> SdfShape:
    return cook_sdf_shape(
        *torus_mesh(0.4, 0.1, around=24, tube=12), resolution=RESOLUTION
    )


def _tolerance(real) -> float:
    return 1e-9 if real == vd.f64 else 2e-5


def _body(scene: Scene, position, mass=1.0, inertia=(0.1, 0.1, 0.1)):
    return scene.spawn_body(0, mass=mass, inertia=inertia, position=position)


def _run(scene: Scene) -> dict:
    """Per candidate pair with points (shape row A, B's leaf): its point records."""
    scene.write_settings(DT, SUBSTEPS)
    scene.broadphase()(*scene.broadphase_arguments())
    scene.narrowphase()(*scene.narrowphase_arguments())
    return {(a, b): records for a, b, records in scene.contact_points()}


def _check_records(records, real) -> None:
    """Unit normals from B toward A, and witnesses one distance apart along them, each within the margin."""
    normals = records[:, POINT_NORMAL : POINT_NORMAL + 3]
    np.testing.assert_allclose(
        np.linalg.norm(normals, axis=1), 1.0, atol=10 * _tolerance(real)
    )
    np.testing.assert_allclose(
        records[:, 3:6],
        records[:, 0:3] - records[:, 6:7] * normals,
        atol=10 * _tolerance(real) + 1e-12,
    )
    assert np.all(records[:, 6] <= LIMIT * (1.0 + 1e-6))


def _corners(points, half, tolerance) -> int:
    corners = np.array(
        [[sx * half[0], sy * half[1]] for sx in (-1, 1) for sy in (-1, 1)]
    )
    return int(
        np.sum(
            np.min(
                np.linalg.norm(points[:, None, 0:2] - corners[None], axis=2),
                axis=0,
            )
            <= tolerance
        )
    )


@pytest.mark.parametrize("real", REALS)
def test_a_box_field_on_a_plane_touches_at_its_bottom_corners(real):
    scene = Scene(1, real=real)
    plane = scene.attach_plane(0)
    depth = 0.004
    box = scene.attach_sdf(
        _body(scene, (0.0, 0.0, HALF[2] - depth)), scene.add_sdf_shape(_box())
    )
    found = _run(scene)
    records = found[(scene.shapes.row(box), scene.shapes.row(plane))]
    assert set(found) == {(scene.shapes.row(box), scene.shapes.row(plane))}
    _check_records(records, real)
    assert len(records) == 4
    np.testing.assert_allclose(
        records[:, POINT_NORMAL : POINT_NORMAL + 3],
        [[0.0, 0.0, 1.0]] * 4,
        atol=1e-12,
    )
    np.testing.assert_allclose(records[:, 6], -depth, atol=_tolerance(real))
    np.testing.assert_allclose(records[:, 5], 0.0, atol=_tolerance(real))
    assert _corners(records[:, 0:3], HALF, 1e-5) >= 3


@pytest.mark.parametrize("real", REALS)
def test_a_sphere_on_a_static_field_takes_its_center_probe(real):
    """The sphere is A and the field B, so the records turn to B toward A: up, out of the box's top."""
    scene = Scene(1, real=real)
    field = scene.attach_sdf(None, scene.add_sdf_shape(_box()), world=0)
    radius = 0.2
    depth = 0.01
    sphere = scene.attach_shape(
        _body(scene, (0.1, 0.05, HALF[2] + radius - depth)),
        ShapeKind.SPHERE,
        [radius],
    )
    found = _run(scene)
    records = found[(scene.shapes.row(sphere), scene.shapes.row(field))]
    _check_records(records, real)
    deepest = records[np.argmin(records[:, 6])]
    np.testing.assert_allclose(
        deepest[6], -depth, atol=10 * _tolerance(real) + 1e-9
    )
    np.testing.assert_allclose(
        deepest[POINT_NORMAL : POINT_NORMAL + 3], [0.0, 0.0, 1.0], atol=1e-6
    )
    np.testing.assert_allclose(deepest[3:6], [0.1, 0.05, HALF[2]], atol=1e-5)
    assert np.all(records[:, POINT_NORMAL + 2] > 0.5)


@pytest.mark.parametrize("real", REALS)
def test_two_box_fields_touch_over_their_overlap(real):
    scene = Scene(1, real=real)
    number = scene.add_sdf_shape(_box())
    lower = scene.attach_sdf(None, number, world=0)
    depth = 0.004
    shift = np.array([0.3, 0.2])
    upper = scene.attach_sdf(
        _body(scene, (*shift, 2 * HALF[2] - depth)), number
    )
    found = _run(scene)
    records = found[(scene.shapes.row(upper), scene.shapes.row(lower))]
    _check_records(records, real)
    h = _box().field.h
    touching = records[records[:, 6] < 0.0]
    np.testing.assert_allclose(touching[:, 6], -depth, atol=0.5 * h)
    np.testing.assert_allclose(touching[:, POINT_NORMAL + 2], 1.0, atol=1e-3)
    # Two of the overlap's corners lie on one box's face: the upper's corner over the lower's top, and the lower's
    # corner under the upper's bottom. The other two lie on both boxes' edges, which the fields round by a cell.
    clean = np.array([shift - HALF[0:2], HALF[0:2]])
    reached = np.min(
        np.linalg.norm(touching[:, None, 0:2] - clean[None], axis=2), axis=0
    )
    np.testing.assert_allclose(reached, 0.0, atol=1e-5)


@pytest.mark.parametrize("real", REALS)
def test_a_torus_field_on_a_mesh_touches_each_triangle_along_its_ring(real):
    scene = Scene(1, real=real)
    corners = np.array(
        [[-1.0, -1.0, 0.0], [1.0, -1.0, 0.0], [1.0, 1.0, 0.0], [-1.0, 1.0, 0.0]]
    )
    scene.attach_mesh(0, corners, np.array([[0, 1, 2], [0, 2, 3]]))
    depth = 0.003
    torus = scene.attach_sdf(
        _body(scene, (0.05, 0.02, 0.1 - depth)), scene.add_sdf_shape(_torus())
    )
    found = _run(scene)
    assert {a for a, _ in found} == {scene.shapes.row(torus)}
    assert len(found) == 2
    every = np.concatenate(list(found.values()))
    _check_records(every, real)
    np.testing.assert_allclose(
        np.min(every[:, 6]), -depth, atol=10 * _tolerance(real) + 1e-9
    )
    touching = every[every[:, 6] < 0.0]
    np.testing.assert_allclose(
        touching[:, POINT_NORMAL : POINT_NORMAL + 3],
        [[0.0, 0.0, 1.0]] * len(touching),
        atol=1e-6,
    )
    # the deepest points lie on the ring the torus rests on
    ring = np.linalg.norm(touching[:, 0:2] - [0.05, 0.02], axis=1)
    np.testing.assert_allclose(ring, 0.4, atol=0.02)


def test_a_field_beyond_the_margin_has_no_points():
    scene = Scene(1)
    scene.attach_plane(0)
    scene.attach_sdf(
        _body(scene, (0.0, 0.0, HALF[2] + 2 * LIMIT)),
        scene.add_sdf_shape(_box()),
    )
    assert _run(scene) == {}
    assert scene.contacts.found.to_numpy()[0] == 1


def test_sdf_pairs_past_the_capacity_grow_the_buffer():
    scene = Scene(1, capacity=32)
    plane = scene.attach_plane(0)
    number = scene.add_sdf_shape(_box())
    count = SDF_PAIR_CAPACITY + 1
    boxes = [
        scene.attach_sdf(_body(scene, (1.2 * i, 0.0, HALF[2] - 0.002)), number)
        for i in range(count)
    ]
    assert len(_run(scene)) == SDF_PAIR_CAPACITY
    assert scene.contacts.found.to_numpy()[0] == count
    assert scene.grow_sdf_pairs()
    assert scene.sdf_pair_capacity == 2 * SDF_PAIR_CAPACITY
    found = _run(scene)
    assert set(found) == {
        (scene.shapes.row(box), scene.shapes.row(plane)) for box in boxes
    }
    assert not scene.grow_sdf_pairs()
    scene.validate()


def _box_inertia(mass, half):
    x, y, z = half
    return mass / 3.0 * np.array([y * y + z * z, x * x + z * z, x * x + y * y])


@pytest.mark.parametrize("real", REALS)
def test_a_dropped_box_field_rests_as_the_box_does(real):
    """A field of a box and the box itself, dropped tilted on a plane, both settle flat at the box's half height."""
    poses = []
    for field in (True, False):
        scene = Scene(1, real=real, capacity=8, pair_capacity=8)
        scene.attach_plane(0)
        turn = 0.1
        body = scene.spawn_body(
            0,
            mass=2.0,
            inertia=_box_inertia(2.0, HALF),
            position=(0.0, 0.0, 0.25),
            rotation=(np.cos(turn / 2), np.sin(turn / 2), 0.0, 0.0),
        )
        if field:
            scene.attach_sdf(body, scene.add_sdf_shape(_box()))
        else:
            scene.attach_shape(body, ShapeKind.BOX, HALF)
        scene.write_settings(DT, SUBSTEPS)
        step = ContactStep.for_scene(scene, SUBSTEPS)
        arguments = scene.step_arguments()
        for _ in range(150):
            step(*arguments)
        q = (
            scene.bodies.storages["q"]
            .to_numpy()
            .astype(np.float64)[scene.bodies.row(body)]
        )
        poses.append(q)
    for q in poses:
        np.testing.assert_allclose(q[6], HALF[2], atol=2e-3)
        np.testing.assert_allclose(np.abs(q[0]), 1.0, atol=1e-4)
    np.testing.assert_allclose(poses[0][4:7], poses[1][4:7], atol=5e-3)

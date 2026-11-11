"""Hydroelastic pairs: patches between pressure fields, their pieces summed into a bin's points by stiffness, against
the closed forms of flat contact; then a patch's torsion and a peg in a cup."""

from __future__ import annotations

from functools import cache

import numpy as np
import pytest
import vernon_dsl as vd
from engine.physics.bodies import Scene
from engine.physics.islands import ContactStep
from engine.physics.kernels import MARGIN_SPEED
from engine.physics.narrowphase import (
    HYDRO_PRESSED,
    POINT_NORMAL,
    POINT_STIFFNESS,
)
from engine.physics.sdf import BRICK, SdfShape, cook_sdf_shape
from engine.physics.template import Material, ShapeKind
from test_sdf import box_mesh
from test_sdf_contacts import _box_inertia

DT = 0.01
SUBSTEPS = 2
LIMIT = MARGIN_SPEED * DT / SUBSTEPS
HALF = np.array([0.5, 0.4, 0.1])
RESOLUTION = 32
REALS = [vd.f64, vd.f32]
SOFT = Material(
    friction=0.5, hydroelastic_modulus=1e6, hydroelastic_thickness=0.01
)


@cache
def _box() -> SdfShape:
    return cook_sdf_shape(*box_mesh(HALF), resolution=RESOLUTION)


def _pieces(field, slope_a, slope_b, other_distance, limit):
    """The patch pieces of a field against a shape of distance `other_distance` (points in the field's frame), as the
    kernel finds them: per live tetrahedron its gap, centroid, normal and stiffness, in the field's frame."""
    stored = np.argwhere(field.index >= 0)[:, ::-1]
    entries = field.index[field.index >= 0]
    cells = np.stack(
        np.meshgrid(*(np.arange(BRICK),) * 3, indexing="ij"), axis=-1
    ).reshape(-1, 3)[:, ::-1]
    corners = np.array([[c % 2, (c // 2) % 2, c // 4] for c in range(8)])
    at = (stored[:, None, :] * BRICK + cells[None]).reshape(-1, 3)
    entry = np.repeat(entries, len(cells))
    local = np.tile(cells, (len(stored), 1))
    grid = local[:, None, :] + corners[None]
    low = field.low + field.h * at
    points = low[:, None, :] + field.h * corners[None]
    pa = (
        -slope_a
        * field.samples[
            entry[:, None], grid[..., 2], grid[..., 1], grid[..., 0]
        ]
    )
    pb = -slope_b * other_distance(points.reshape(-1, 3)).reshape(-1, 8)
    above = np.sum(pa > pb, axis=1)
    live = (above > 0) & (above < 8)
    low, points, pa, pb = low[live], points[live], pa[live], pb[live]
    out = []
    for t in range(6):
        a = t // 2
        b = [x for x in range(3) if x != a][t % 2]
        c = 3 - a - b
        path = [0, 1 << a, (1 << a) + (1 << b), 7]
        f = pa[:, path] - pb[:, path]
        p = pa[:, path]
        tet = points[:, path]
        ups = np.sum(f > 0, axis=1)
        order = np.argsort(~(f > 0), axis=1, kind="stable")

        def cut(i, j, f=f, tet=tet):
            fi = np.take_along_axis(f, i[:, None], 1)
            fj = np.take_along_axis(f, j[:, None], 1)
            start = tet[np.arange(len(i)), i]
            return start + fi / np.where(fi == fj, 1.0, fi - fj) * (
                tet[np.arange(len(j)), j] - start
            )

        lone = np.where(ups == 3, order[:, 3], order[:, 0])
        others = np.where((ups == 3)[:, None], order[:, 0:3], order[:, 1:4])
        others = np.sort(others, axis=1)
        pair = ups == 2
        q0 = np.where(
            pair[:, None],
            cut(order[:, 0], order[:, 2]),
            cut(lone, others[:, 0]),
        )
        q1 = np.where(
            pair[:, None],
            cut(order[:, 0], order[:, 3]),
            cut(lone, others[:, 1]),
        )
        q2 = np.where(
            pair[:, None],
            cut(order[:, 1], order[:, 3]),
            cut(lone, others[:, 2]),
        )
        q3 = np.where(pair[:, None], cut(order[:, 1], order[:, 2]), q2)
        first = 0.5 * np.linalg.norm(np.cross(q1 - q0, q2 - q0), axis=1)
        second = 0.5 * np.linalg.norm(np.cross(q2 - q0, q3 - q0), axis=1)
        area = first + second
        slope_f = np.zeros((len(f), 3))
        slope_p = np.zeros((len(f), 3))
        for axis, k in zip((a, b, c), range(3), strict=True):
            slope_f[:, axis] = (f[:, k + 1] - f[:, k]) / field.h
            slope_p[:, axis] = (p[:, k + 1] - p[:, k]) / field.h
        rise = np.linalg.norm(slope_f, axis=1)
        valid = (ups > 0) & (ups < 4) & (area > 0) & (rise > 0)
        safe = np.where(area > 0, area, 1.0)
        centroid = (
            first[:, None] * (q0 + q1 + q2) + second[:, None] * (q0 + q2 + q3)
        ) / (3.0 * safe[:, None])
        normal = slope_f / np.where(rise > 0, rise, 1.0)[:, None]
        ga = np.sum(slope_p * normal, axis=1)
        gb = rise - ga
        valid &= (ga > 0) & (gb > 0)
        g = ga * gb / np.where(rise > 0, rise, 1.0)
        pressure = p[:, 0] + np.sum(slope_p * (centroid - tet[:, 0]), axis=1)
        gap = -pressure / np.where(g > 0, g, 1.0)
        valid &= gap <= limit
        out.append(
            (gap[valid], centroid[valid], normal[valid], (area * g)[valid])
        )
    gap, centroid, normal, stiffness = (
        np.concatenate(column) for column in zip(*out, strict=True)
    )
    pressed = -HYDRO_PRESSED * field.h
    if np.any(gap < pressed):
        keep = gap < pressed
        gap, centroid, normal, stiffness = (
            gap[keep],
            centroid[keep],
            normal[keep],
            stiffness[keep],
        )
    return gap, centroid, normal, stiffness


def _run(scene: Scene) -> dict:
    """Per candidate pair with points (shape row A, B's leaf): its point records."""
    scene.write_settings(DT, SUBSTEPS)
    scene.broadphase()(*scene.broadphase_arguments())
    scene.narrowphase()(*scene.narrowphase_arguments())
    return {(a, b): records for a, b, records in scene.contact_points()}


@pytest.mark.parametrize("real", REALS)
def test_a_box_field_pressed_into_a_soft_plane_carries_the_patch_stiffness(
    real,
):
    """Equal pressure slopes s balance halfway down the overlap: the patch's gap is the depth, and its stiffness the
    bottom's area times s / 2, split over four points whose stiffness-weighted center is the box's."""
    scene = Scene(1, real=real)
    soft = scene.add_material(SOFT)
    plane = scene.attach_plane(0, material=soft)
    depth = 0.004
    body = scene.spawn_body(
        0,
        mass=1.0,
        inertia=(0.1, 0.1, 0.1),
        position=(0.0, 0.0, HALF[2] - depth),
    )
    box = scene.attach_sdf(body, scene.add_sdf_shape(_box()), material=soft)
    found = _run(scene)
    assert set(found) == {(scene.shapes.row(box), scene.shapes.row(plane))}
    records = found[(scene.shapes.row(box), scene.shapes.row(plane))]
    stiffness = records[:, POINT_STIFFNESS]
    middle = 0.5 * (records[:, 0:3] + records[:, 3:6])
    slope = SOFT.pressure_slope
    lift = HALF[2] - depth
    gap, centroid, normal, pieces = _pieces(
        _box().field, slope, slope, lambda p: p[:, 2] + lift, LIMIT
    )
    rtol = 1e-9 if real == vd.f64 else 1e-4
    np.testing.assert_allclose(np.sum(stiffness), np.sum(pieces), rtol=rtol)
    np.testing.assert_allclose(
        np.sum(stiffness * records[:, 6]), np.sum(pieces * gap), rtol=rtol
    )
    np.testing.assert_allclose(
        np.sum(stiffness[:, None] * middle, axis=0),
        np.sum(pieces[:, None] * (centroid + [0.0, 0.0, lift]), axis=0),
        atol=rtol * np.sum(pieces),
    )
    # The field rounds the box's edges, and the pressure's kinks under them, over a cell; the patch is exact but for
    # that rim.
    area = 4 * HALF[0] * HALF[1]
    h = _box().field.h
    rim = 4 * (HALF[0] + HALF[1]) * h / area
    assert len(records) == 4
    np.testing.assert_allclose(
        records[:, POINT_NORMAL : POINT_NORMAL + 3],
        [[0.0, 0.0, 1.0]] * 4,
        atol=0.01,
    )
    np.testing.assert_allclose(
        np.sum(stiffness), area * slope / 2, rtol=rim / 2
    )
    np.testing.assert_allclose(
        np.sum(stiffness * records[:, 6]) / np.sum(stiffness),
        -depth,
        rtol=rim / 2,
    )
    # The cells' split along one diagonal mirrors the rim's pieces unevenly.
    center = np.sum(stiffness[:, None] * middle, axis=0) / np.sum(stiffness)
    np.testing.assert_allclose(center, [0.0, 0.0, -depth / 2], atol=rim * h)
    quadrants = np.sign(middle[:, 0:2])
    assert len({tuple(q) for q in quadrants}) == 4, (
        "a face's points each carry a quadrant of its patch"
    )


MASS = 2.0
SPONGE = Material(
    friction=0.5, hydroelastic_modulus=1e3, hydroelastic_thickness=0.01
)


def _resting(real, material, spin=0.0):
    """The box field on a plane, both of `material`, started at the depth where the patch's closed form carries its
    weight, and turning about z at `spin`."""
    scene = Scene(1, real=real, capacity=8, pair_capacity=8)
    row = scene.add_material(material)
    scene.attach_plane(0, material=row)
    area = 4 * HALF[0] * HALF[1]
    depth = 0.0
    if material.pressure_slope > 0.0:
        depth = MASS * 9.81 / (area * material.pressure_slope / 2)
    x, y, z = HALF
    body = scene.spawn_body(
        0,
        mass=MASS,
        inertia=MASS
        / 3.0
        * np.array([y * y + z * z, x * x + z * z, x * x + y * y]),
        position=(0.0, 0.0, z - depth),
        spin=(0.0, 0.0, spin),
    )
    scene.attach_sdf(body, scene.add_sdf_shape(_box()), material=row)
    scene.write_settings(DT, SUBSTEPS)
    return scene, body


@pytest.mark.parametrize("real", REALS)
def test_a_box_field_rests_where_its_patch_carries_its_weight(real):
    scene, body = _resting(real, SPONGE)
    step = ContactStep.for_scene(scene, SUBSTEPS)
    arguments = scene.step_arguments()
    for _ in range(100):
        step(*arguments)
    q = (
        scene.bodies.storages["q"]
        .to_numpy()
        .astype(np.float64)[scene.bodies.row(body)]
    )
    v = (
        scene.bodies.storages["v"]
        .to_numpy()
        .astype(np.float64)[scene.bodies.row(body)]
    )
    assert np.abs(v).max() < 1e-3
    np.testing.assert_allclose(q[0:4], [1.0, 0.0, 0.0, 0.0], atol=1e-4)
    slope = SPONGE.pressure_slope
    gap, _, _, pieces = _pieces(
        _box().field, slope, slope, lambda p: p[:, 2] + q[6], LIMIT
    )
    np.testing.assert_allclose(
        np.sum(pieces * -gap),
        MASS * 9.81,
        rtol=1e-3 if real == vd.f64 else 1e-2,
    )


def _spin_down(real, material, steps=5, spin=2.0):
    scene, body = _resting(real, material, spin)
    step = ContactStep.for_scene(scene, SUBSTEPS)
    arguments = scene.step_arguments()
    for _ in range(steps):
        step(*arguments)
    v = (
        scene.bodies.storages["v"]
        .to_numpy()
        .astype(np.float64)[scene.bodies.row(body)]
    )
    x, y, _ = HALF
    return (spin - v[2]) / (steps * DT) * MASS / 3.0 * (x * x + y * y)


@pytest.mark.parametrize("real", REALS)
def test_a_patch_resists_spin_by_its_spread_of_pressure(real):
    """A face spinning on a plane slows by mu m g times its mean lever over a uniform pressure. Each point carries a
    quadrant's force at the quadrant's center, which falls short of the mean lever by under a tenth; SDF points at a
    face's corners resist far more."""
    grid = (np.arange(400) + 0.5) / 400
    x, y = np.meshgrid(HALF[0] * (2 * grid - 1), HALF[1] * (2 * grid - 1))
    lever = np.mean(np.hypot(x, y))
    torque = SPONGE.friction * MASS * 9.81 * lever
    hydro = _spin_down(real, SPONGE)
    corners = _spin_down(real, Material(friction=SPONGE.friction))
    assert 0.9 * torque < hydro < torque
    assert corners > 1.3 * torque


CUP = 0.15
POCKET = 0.08
CUP_HEIGHT = 0.08
FLOOR = 0.03


def cup_mesh():
    """A square cup of half width `CUP` and half height `CUP_HEIGHT` about its center, its pocket of half width
    `POCKET` open at the top down to `FLOOR` above its bottom."""
    ring = np.array([[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]])
    floor = -CUP_HEIGHT + FLOOR
    vertices = np.concatenate(
        [
            np.column_stack([CUP * ring, np.full(4, -CUP_HEIGHT)]),
            np.column_stack([CUP * ring, np.full(4, CUP_HEIGHT)]),
            np.column_stack([POCKET * ring, np.full(4, CUP_HEIGHT)]),
            np.column_stack([POCKET * ring, np.full(4, floor)]),
        ]
    )
    faces = [[0, 2, 1], [0, 3, 2], [12, 13, 14], [12, 14, 15]]
    for k in range(4):
        j = (k + 1) % 4
        # the outer sides, the top's ring and the pocket's walls, each a quad from edge k to edge j
        for low, high in ((0, 4), (4, 8), (8, 12)):
            faces += [
                [low + k, low + j, high + j],
                [low + k, high + j, high + k],
            ]
    return vertices, np.array(faces)


@pytest.mark.parametrize("real", REALS)
def test_a_peg_dropped_into_a_cup_settles_on_its_floor(real):
    """A hydroelastic box dropped off center and tilted into a static cup's pocket meets its walls and floor in
    patches of one pair, and rests upright on the floor within the pocket."""
    scene = Scene(1, real=real, capacity=8, pair_capacity=8)
    firm = scene.add_material(
        Material(
            friction=0.3, hydroelastic_modulus=1e5, hydroelastic_thickness=0.01
        )
    )
    cup = cook_sdf_shape(*cup_mesh(), resolution=48)
    cup.validate()
    scene.attach_sdf(
        None,
        scene.add_sdf_shape(cup),
        world=0,
        position=(0.0, 0.0, CUP_HEIGHT),
        material=firm,
    )
    half = np.array([0.07, 0.07, 0.06])
    turn = 0.1
    peg = scene.spawn_body(
        0,
        mass=1.0,
        inertia=_box_inertia(1.0, half),
        position=(0.006, -0.004, FLOOR + half[2] + 0.02),
        rotation=(np.cos(turn / 2), np.sin(turn / 2), 0.0, 0.0),
    )
    scene.attach_shape(peg, ShapeKind.BOX, half, material=firm)
    scene.write_settings(DT, SUBSTEPS)
    step = ContactStep.for_scene(scene, SUBSTEPS)
    arguments = scene.step_arguments()
    for _ in range(80):
        step(*arguments)
    q = (
        scene.bodies.storages["q"]
        .to_numpy()
        .astype(np.float64)[scene.bodies.row(peg)]
    )
    v = (
        scene.bodies.storages["v"]
        .to_numpy()
        .astype(np.float64)[scene.bodies.row(peg)]
    )
    assert np.abs(v).max() < 1e-2
    np.testing.assert_allclose(np.abs(q[0]), 1.0, atol=1e-3)
    np.testing.assert_allclose(q[6], FLOOR + half[2], atol=1e-3)
    assert np.all(np.abs(q[4:6]) + half[0:2] <= POCKET + 1e-3), (
        "the peg stays within the pocket's walls"
    )

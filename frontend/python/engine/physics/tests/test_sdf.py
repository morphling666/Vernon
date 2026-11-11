from __future__ import annotations

from typing import Annotated

import numpy as np
import pytest
import vernon_dsl as vd
from engine.physics.bodies import Scene
from engine.physics.narrowphase import SdfTable, sdf_sample
from engine.physics.sdf import (
    BRICK,
    POINT_CHUNK,
    SparseSdf,
    cook_sdf,
    cook_sdf_shape,
    signed_distances,
    surface_points,
)
from engine.physics.spatial import REAL


@vd.kernel(workgroup_size=(64, 1, 1))
def sample_fields(
    sdfs: SdfTable,
    fields: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    points: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    out: vd.TensorView[REAL, (vd.dyn, 4), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = gid[0]
    if i < count:
        distance, gradient = sdf_sample(sdfs, fields[i], points[i])
        out[i, 0] = distance
        for e in vd.static(range(3)):
            out[i, 1 + e] = gradient[e]


def box_mesh(half):
    hx, hy, hz = half
    vertices = np.array(
        [
            [sx * hx, sy * hy, sz * hz]
            for sz in (-1, 1)
            for sy in (-1, 1)
            for sx in (-1, 1)
        ]
    )
    faces = np.array(
        [
            [0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6],
            [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7],
            [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5],
        ]
    )  # fmt: skip
    return vertices, faces


def box_distance(points, half):
    q = np.abs(points) - half
    return np.linalg.norm(np.maximum(q, 0.0), axis=1) + np.minimum(
        np.max(q, axis=1), 0.0
    )


def sphere_mesh(radius, subdivisions):
    t = (1.0 + np.sqrt(5.0)) / 2.0
    vertices = [
        [-1, t, 0],
        [1, t, 0],
        [-1, -t, 0],
        [1, -t, 0],
        [0, -1, t],
        [0, 1, t],
        [0, -1, -t],
        [0, 1, -t],
    ]
    vertices += [[t, 0, -1], [t, 0, 1], [-t, 0, -1], [-t, 0, 1]]
    faces = [
        [0, 11, 5], [0, 5, 1], [0, 1, 7], [0, 7, 10], [0, 10, 11], [1, 5, 9], [5, 11, 4], [11, 10, 2],
        [10, 7, 6], [7, 1, 8], [3, 9, 4], [3, 4, 2], [3, 2, 6], [3, 6, 8], [3, 8, 9], [4, 9, 5],
        [2, 4, 11], [6, 2, 10], [8, 6, 7], [9, 8, 1],
    ]  # fmt: skip
    vertices = [
        np.array(v, dtype=np.float64) / np.linalg.norm(v) for v in vertices
    ]
    for _ in range(subdivisions):
        middle = {}

        def midpoint(i, j, middle=middle):
            key = (min(i, j), max(i, j))
            if key not in middle:
                m = vertices[i] + vertices[j]
                vertices.append(m / np.linalg.norm(m))
                middle[key] = len(vertices) - 1
            return middle[key]

        refined = []
        for a, b, c in faces:
            ab, bc, ca = midpoint(a, b), midpoint(b, c), midpoint(c, a)
            refined += [[a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]]
        faces = refined
    return np.array(vertices) * radius, np.array(faces)


def torus_mesh(major, minor, around=48, tube=24):
    u, v = np.meshgrid(
        np.arange(around) * 2 * np.pi / around,
        np.arange(tube) * 2 * np.pi / tube,
        indexing="ij",
    )
    ring = major + minor * np.cos(v)
    vertices = np.stack(
        [ring * np.cos(u), ring * np.sin(u), minor * np.sin(v)], axis=-1
    ).reshape(-1, 3)
    i, j = np.meshgrid(np.arange(around), np.arange(tube), indexing="ij")
    a = i * tube + j
    b = ((i + 1) % around) * tube + j
    c = ((i + 1) % around) * tube + (j + 1) % tube
    d = i * tube + (j + 1) % tube
    faces = np.concatenate(
        [
            np.stack([a, b, c], -1).reshape(-1, 3),
            np.stack([a, c, d], -1).reshape(-1, 3),
        ]
    )
    return vertices, faces


def band_points(sdf: SparseSdf, distance, count, seed):
    """Random points of the field's box whose analytic distance lies within the band."""
    rng = np.random.default_rng(seed)
    points = rng.uniform(sdf.low, sdf.high, size=(count * 20, 3))
    return points[np.abs(distance(points)) <= sdf.band][:count]


def test_signed_distances_to_a_box_mesh_are_the_box_distance():
    half = np.array([0.3, 0.2, 0.1])
    vertices, faces = box_mesh(half)
    points = np.random.default_rng(1).uniform(-0.6, 0.6, size=(500, 3))
    np.testing.assert_allclose(
        signed_distances(points, vertices, faces),
        box_distance(points, half),
        atol=1e-12,
    )


def test_a_box_field_samples_its_distance_and_gradient_near_the_surface():
    half = np.array([0.3, 0.2, 0.1])
    sdf = cook_sdf(*box_mesh(half), resolution=32)
    sdf.validate()
    points = band_points(sdf, lambda p: box_distance(p, half), 400, 2)
    distance, _ = sdf.sample(points)
    error = np.abs(distance - box_distance(points, half))
    assert np.max(error) < 0.5 * sdf.h, (
        "trilinear samples miss a distance kink by under half a cell"
    )
    assert np.median(error) < 1e-9, (
        "away from edges and medial planes, the distance is linear"
    )
    normals = np.concatenate([np.eye(3), -np.eye(3)])
    offsets = np.random.default_rng(4).uniform(-0.03, 0.03, size=(6, 3))
    for normal, offset in zip(normals, offsets, strict=True):
        along = np.abs(normal) > 0
        at = np.where(along, normal * half + offset * 0.5, offset)
        _, gradient = sdf.sample(at[None])
        np.testing.assert_allclose(gradient[0], normal, atol=1e-6)


def test_a_sphere_field_matches_the_sphere_to_its_faceting():
    sdf = cook_sdf(*sphere_mesh(0.5, 3), resolution=32)
    sdf.validate()
    points = band_points(sdf, lambda p: np.linalg.norm(p, axis=1) - 0.5, 400, 3)
    distance, gradient = sdf.sample(points)
    np.testing.assert_allclose(
        distance, np.linalg.norm(points, axis=1) - 0.5, atol=5e-3
    )
    radial = points / np.linalg.norm(points, axis=1, keepdims=True)
    assert (
        np.min(
            np.sum(gradient * radial, axis=1) / np.linalg.norm(gradient, axis=1)
        )
        > 0.99
    )


def test_bricks_cover_only_the_band_about_the_surface():
    sdf = cook_sdf(*sphere_mesh(0.5, 2), resolution=32)
    middle = sdf.bricks // 2
    assert 0 < len(sdf.samples) < sdf.index.size
    assert sdf.index[tuple(middle[::-1])] == -1 and sdf.index[0, 0, 0] == -1, (
        "deep and far bricks are not stored"
    )
    center, _ = sdf.sample([[0.0, 0.0, 0.0]])
    assert center[0] == pytest.approx(-0.5, abs=BRICK * sdf.h), (
        "the center's cone tip is off by a coarse cell"
    )


def test_a_torus_field_is_positive_in_its_hole_and_negative_in_its_tube():
    sdf = cook_sdf(*torus_mesh(0.4, 0.1), resolution=48)
    sdf.validate()
    distance, _ = sdf.sample(
        [[0.0, 0.0, 0.0], [0.4, 0.0, 0.0], [0.0, 0.4, 0.05], [0.0, 0.0, 0.5]]
    )
    assert distance[0] == pytest.approx(0.3, abs=BRICK * sdf.h), (
        "the hole's cone tip is off by a coarse cell"
    )
    assert distance[1] == pytest.approx(-0.1, abs=0.01)
    assert distance[2] < 0.0
    assert distance[3] > 0.0


def test_a_point_outside_the_box_adds_its_distance_to_the_box():
    half = np.array([0.3, 0.2, 0.1])
    sdf = cook_sdf(*box_mesh(half), resolution=16)
    far = np.array([[3.0, 0.0, 0.0], [0.0, -2.0, 1.0]])
    distance, gradient = sdf.sample(far)
    np.testing.assert_allclose(distance, box_distance(far, half), rtol=0.05)
    np.testing.assert_allclose(gradient[0], [1.0, 0.0, 0.0], atol=1e-12)


def test_validate_finds_a_brick_named_twice():
    sdf = cook_sdf(*box_mesh(np.array([0.3, 0.2, 0.1])), resolution=16)
    index = sdf.index.copy()
    named = np.argwhere(index >= 0)
    index[tuple(named[1])] = index[tuple(named[0])]
    broken = SparseSdf(
        sdf.low, sdf.h, sdf.bricks, sdf.coarse, index, sdf.samples, sdf.band
    )
    with pytest.raises(AssertionError):
        broken.validate()


def test_surface_points_keep_every_corner_and_cover_the_surface():
    half = np.array([0.3, 0.2, 0.1])
    vertices, faces = box_mesh(half)
    spacing = 0.05
    points = surface_points(vertices, faces, spacing)
    for corner in vertices:
        assert np.min(np.linalg.norm(points - corner, axis=1)) == 0.0
    dense = surface_points(vertices, faces, spacing / 8)
    nearest = np.min(
        np.linalg.norm(dense[:, None, :] - points[None, :, :], axis=2), axis=1
    )
    assert np.max(nearest) <= spacing * np.sqrt(3.0), (
        "every part of the surface lies within a cube of a point"
    )
    area = 2 * (
        4 * half[0] * half[1] + 4 * half[0] * half[2] + 4 * half[1] * half[2]
    )
    assert len(points) <= 4 * area / spacing**2, (
        "about one point per cube the surface passes"
    )


def test_a_shape_chunks_its_points_into_tight_spheres():
    shape = cook_sdf_shape(*torus_mesh(0.4, 0.1), resolution=32)
    shape.validate()
    assert len(shape.chunks) == -(-len(shape.points) // POINT_CHUNK)
    shuffled = np.random.default_rng(8).permutation(shape.points)[
        : len(shape.points) // POINT_CHUNK * POINT_CHUNK
    ]
    runs = shuffled.reshape(-1, POINT_CHUNK, 3)
    spread = np.median(
        np.max(
            np.linalg.norm(runs - runs.mean(axis=1, keepdims=True), axis=2),
            axis=1,
        )
    )
    assert np.median(shape.chunks[:, 3]) < spread / 2, (
        "the Z order packs a chunk far tighter than a random order"
    )
    np.testing.assert_allclose(shape.extent, [0.5, 0.5, 0.1], rtol=1e-9)


@pytest.mark.parametrize("real", [vd.f64, vd.f32])
def test_the_table_samples_as_the_field_does(real):
    scene = Scene(1, real=real)
    box = scene.add_sdf(*box_mesh(np.array([0.3, 0.2, 0.1])), resolution=16)
    torus = scene.add_sdf(*torus_mesh(0.4, 0.1), resolution=24)
    rng = np.random.default_rng(7)
    fields = np.repeat(np.array([box, torus], dtype=np.int32), 300)
    points = np.concatenate(
        [rng.uniform(-0.6, 0.6, (300, 3)), rng.uniform(-0.8, 0.8, (300, 3))]
    )
    out = vd.storage.zeros(dtype=real, shape=(len(points), 4))
    sample_fields(
        scene.sdf_table(),
        vd.storage.from_numpy(fields),
        vd.storage.from_numpy(np.ascontiguousarray(points, dtype=scene.dtype)),
        out,
        len(points),
        grid=(-(-len(points) // 64), 1, 1),
        specializations={REAL: real},
    )
    got = out.to_numpy()
    tolerance = 1e-12 if real == vd.f64 else 1e-5
    for number in (box, torus):
        rows = fields == number
        distance, gradient = scene.sdf(number).field.sample(points[rows])
        np.testing.assert_allclose(got[rows, 0], distance, atol=tolerance)
        np.testing.assert_allclose(
            got[rows, 1:4], gradient, atol=tolerance * 1e3
        )


def test_a_mesh_without_faces_does_not_cook():
    with pytest.raises(ValueError):
        cook_sdf(np.zeros((3, 3)), np.zeros((0, 3)))

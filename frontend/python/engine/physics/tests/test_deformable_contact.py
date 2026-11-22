"""Offset Geometric Contact of deformables against colliders and the ground (deformable_contact.py)."""

from __future__ import annotations

from dataclasses import replace

import numpy as np
import pytest
import vernon_dsl as vd
from deformable_harness import (
    NO_GRAVITY,
    cloth,
    grid_cloth,
    grid_solid,
    masses,
    pairs,
    pool_for,
    rod,
    solid,
    spawn_all,
    spawned,
)
from engine.physics.deformable_contact import (
    ATTACHMENT,
    BOUND_SHARE,
    CONTACT_A,
    CONTACT_B,
    CONTACT_KIND,
    FEATURE_EDGE,
    FEATURE_FACE,
    ColliderCapacity,
    ColliderMesh,
    box_collider,
    convex_collider,
    cook_colliders,
    pose_row,
    sphere_collider,
)
from engine.physics.deformable_pool import DeformableMaterial, Hold
from engine.physics.ground import Plane
from engine.physics.template import GRAVITY
from engine.physics.vbd import VbdOptions

H = 1.0 / 600.0


def _box_distance(
    points: np.ndarray, center, half, rotation=None
) -> np.ndarray:
    """The signed distance from each point to a box of `half` extents posed at `center` with `rotation`."""
    rotation = np.eye(3) if rotation is None else rotation
    q = np.abs((points - np.asarray(center)) @ rotation) - np.asarray(half)
    return np.linalg.norm(np.maximum(q, 0.0), axis=1) + np.minimum(
        q.max(axis=1), 0.0
    )


def _record_distances(records: np.ndarray, points: np.ndarray) -> np.ndarray:
    kind = records[:, CONTACT_KIND]
    a = records[:, CONTACT_A : CONTACT_A + 3]
    b = records[:, CONTACT_B : CONTACT_B + 3]
    face = np.einsum("ij,ij->i", b, points - a)
    edge = b - a
    share = np.clip(
        np.einsum("ij,ij->i", points - a, edge)
        / np.maximum(np.einsum("ij,ij->i", edge, edge), 1e-30),
        0,
        1,
    )
    closest = np.where(
        (kind == FEATURE_EDGE)[:, None], a + share[:, None] * edge, a
    )
    return np.where(
        kind == FEATURE_FACE, face, np.linalg.norm(points - closest, axis=1)
    )


def _even(points: np.ndarray) -> np.ndarray:
    return points[: points.shape[0] - points.shape[0] % 2]


def _sheet(size, cells, origin, material=None, **kw):
    positions, triangles = grid_cloth(size, cells, origin)
    return cloth(
        positions,
        triangles,
        material or DeformableMaterial.cloth(damping=2e-3),
        **kw,
    )


def _weight_impulse(pool, handle, dt: float) -> np.ndarray:
    return np.array([0.0, 0.0, -GRAVITY * dt * masses(pool, handle).sum()])


def test_collider_cooking_lists_every_feature_once():
    quad = ColliderMesh(
        np.array([[0.0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]]),
        np.array([[0, 1, 2], [0, 2, 3]]),
    )
    cooked = cook_colliders(
        [box_collider((0.1, 0.2, 0.3)), sphere_collider(0.2, 80), quad]
    )
    cooked.validate()
    assert cooked.count == 3
    # A closed mesh's every edge has a side; the quad's 4 border edges have none.
    assert np.count_nonzero(np.abs(cooked.sides).max(axis=2) == 0.0) == 4
    # Three triangles on one edge have no side across it.
    book = ColliderMesh(
        np.array([[0.0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [0, -1, 0]]),
        [[0, 1, 2], [1, 0, 3], [0, 1, 4]],
    )
    with pytest.raises(ValueError):
        cook_colliders([book])


def test_a_point_lists_its_nearest_feature_of_a_posed_box_once():
    """Points within the contact radius of a box turned and moved off the origin, as two-point strands: each lists
    exactly one feature, whose distance is the point's distance to the box, and its bound is its share of the least
    distance of it and its strand."""
    rng = np.random.default_rng(11)
    half = np.array([0.1, 0.15, 0.05])
    center = np.array([0.3, -0.2, 0.5])
    orientation = np.array([np.cos(0.3), 0.3, -0.5, 0.8])
    rotation = pose_row(center, orientation)[:9].reshape(3, 3)
    radius = 0.03
    points = center + rng.uniform(-1.0, 1.0, size=(4000, 3)) * (
        half.max() + radius
    )
    distance = _box_distance(points, center, half, rotation)
    points = _even(points[(distance > 1e-4) & (distance < radius - 1e-4)][:500])
    distance = _box_distance(points, center, half, rotation)
    options = VbdOptions(contact_radius=radius, contact_query=0.05)
    part = pairs(points)
    pool, (handle,) = spawned(
        part,
        options=options,
        colliders=[box_collider(half)],
        gravity=NO_GRAVITY,
    )
    pool.set_collider_pose(0, 0, center, orientation)
    pool.predict(H)
    pool.detect()
    records, counts, bounds = pool.contact_list(handle)
    n = points.shape[0]
    np.testing.assert_array_equal(counts[:n], 1)
    np.testing.assert_allclose(
        _record_distances(records[:n, 0], points), distance, atol=1e-12
    )
    strand = np.repeat(bounds[n:], 2)
    np.testing.assert_allclose(
        bounds[:n], BOUND_SHARE * np.minimum(distance, strand), atol=1e-12
    )
    kinds = np.bincount(records[:n, 0, CONTACT_KIND].astype(int), minlength=3)
    assert np.all(kinds > 0), kinds


def test_contact_gradients_match_finite_differences_of_their_energies():
    """Points over both stages of the offset energy, near faces, edges and corners of a box and over the ground."""
    rng = np.random.default_rng(12)
    half = np.array([0.1, 0.1, 0.1])
    center = np.array([0.0, 0.0, 0.2])
    radius = 0.02
    points = center + rng.uniform(-1.0, 1.0, size=(3000, 3)) * (half + radius)
    distance = _box_distance(points, center, half)
    points = points[(distance > 2e-3) & (distance < radius - 2e-3)][:200]
    points = _even(
        np.concatenate([points, [[0.5, 0.5, 0.004], [0.5, 0.6, 0.015]]])
    )
    options = VbdOptions(contact_radius=radius, contact_stiffness=1e3)
    pool, (handle,) = spawned(
        pairs(points),
        options=options,
        colliders=[box_collider(half)],
        gravity=NO_GRAVITY,
        ground=Plane(),
    )
    pool.set_collider_pose(0, 0, center)
    pool.predict(H)
    pool.detect()
    n = points.shape[0]
    _, counts, _ = pool.contact_list(handle)
    assert np.all(counts[:n] >= 1)
    energies, gradients = pool.contact_terms(handle, points)
    energies, gradients = energies[:n], gradients[:n]
    assert np.all(energies > 0.0)
    step = 1e-7
    for axis in range(3):
        plus = points.copy()
        plus[:, axis] += step
        minus = points.copy()
        minus[:, axis] -= step
        difference = (
            pool.contact_terms(handle, plus)[0][:n]
            - pool.contact_terms(handle, minus)[0][:n]
        ) / (2 * step)
        np.testing.assert_allclose(
            gradients[:, axis],
            difference,
            rtol=1e-5,
            atol=1e-6 * np.abs(gradients).max(),
        )


def test_the_incremental_potential_decreases_every_iteration_in_contact():
    """A scattered sheet lying within the contact radius of a box's top, without friction: each bounded, backtracked
    sweep lowers the substep's potential, offset energies included."""
    part = _sheet(
        (0.3, 0.3),
        (8, 8),
        (-0.15, -0.15, 0.106),
        DeformableMaterial.cloth(bending=1e-4),
    )
    options = VbdOptions(
        substeps=1, iterations=1, friction=0.0, contact_radius=0.01
    )
    pool, (handle,) = spawned(
        part, options=options, colliders=[box_collider((0.1, 0.1, 0.1))]
    )
    rng = np.random.default_rng(13)
    pool.set_positions(
        handle, part.rest + 0.003 * rng.normal(size=part.rest.shape)
    )
    pool.predict(H * 10)
    pool.detect()
    assert pool.contact_list(handle)[1].sum() > 20
    potentials = [pool.potential(handle)]
    for _ in range(30):
        pool.sweep()
        potentials.append(pool.potential(handle))
    potentials = np.array(potentials)
    assert np.all(np.diff(potentials) <= 1e-12 * np.abs(potentials).max()), (
        potentials
    )
    assert potentials[-1] < potentials[0]


@pytest.mark.parametrize("real", [vd.f64, vd.f32])
def test_a_cloth_drapes_over_a_box_without_entering_it(real):
    half = (0.1, 0.1, 0.1)
    part = _sheet((0.5, 0.5), (16, 16), (-0.25, -0.25, 0.25), drag=1.0)
    options = VbdOptions(substeps=10, iterations=10)
    pool, (handle,) = spawned(
        part, real=real, options=options, colliders=[box_collider(half)]
    )
    pool.set_collider_pose(0, 0, (0.0, 0.0, 0.1))
    nearest = np.inf
    for _ in range(90):
        pool.step(1.0 / 60.0)
        nearest = min(
            nearest,
            _box_distance(pool.positions(handle), (0.0, 0.0, 0.1), half).min(),
        )
    x = pool.positions(handle)
    assert np.all(np.isfinite(x))
    assert nearest > 0.0
    center = 8 * 17 + 8
    # It lies on the top within the contact radius and its corners hang down the sides.
    assert 0.2 < x[center, 2] < 0.2 + options.contact_radius
    assert x[[0, 16, 16 * 17, 16 * 17 + 16], 2].max() < 0.1


def test_a_deformable_passes_through_the_colliders_it_ignores():
    """Two sheets of one world fall onto a box; the one ignoring it falls through, the other rests on its top."""
    half = (0.1, 0.1, 0.1)
    sheets = [
        _sheet((0.3, 0.3), (6, 6), (-0.15, -0.15, 0.25), ignores=ignores)
        for ignores in ((0,), ())
    ]
    options = VbdOptions(substeps=10, iterations=10)
    pool, (through, resting) = spawned(
        sheets, options=options, colliders=[box_collider(half)]
    )
    pool.set_collider_pose(0, 0, (0.0, 0.0, 0.1))
    for _ in range(30):
        pool.step(1.0 / 60.0)
    assert pool.positions(through)[:, 2].max() < 0.1
    center = pool.positions(resting)[3 * 7 + 3]
    assert 0.2 < center[2] < 0.2 + options.contact_radius
    pool.despawn(through)
    assert not np.any(pool.ignores.to_numpy())


def test_a_fast_cloth_does_not_pass_through_a_thin_plate():
    """At 10 m/s a vertex crosses the 4 mm plate in under a substep; the bound stops it at the surface."""
    half = (0.4, 0.4, 0.002)
    part = _sheet((0.3, 0.3), (10, 10), (-0.15, -0.15, 0.1))
    options = VbdOptions(substeps=10, iterations=10, contact_query=0.05)
    pool, (handle,) = spawned(
        part, options=options, colliders=[box_collider(half)]
    )
    p = handle.particles
    pool.state.v[p.start : p.stop] = np.tile(
        [0.0, 0.0, -10.0], (handle.count, 1)
    )
    lowest = np.inf
    for _ in range(30):
        pool.step(1.0 / 60.0)
        lowest = min(lowest, pool.positions(handle)[:, 2].min())
    assert lowest > half[2]
    assert np.abs(pool.positions(handle)[:, 2] - half[2]).max() < 0.02


def _height_over(
    x: np.ndarray, triangles: np.ndarray, points: np.ndarray
) -> np.ndarray:
    """The sheet's height over each point's xy, from the triangle holding it in projection."""
    heights = np.full(points.shape[0], np.nan)
    for a, b, c in x[triangles]:
        m = np.array([b[:2] - a[:2], c[:2] - a[:2]]).T
        u, v = np.linalg.solve(m, (points[:, :2] - a[:2]).T)
        inside = (u >= 0.0) & (v >= 0.0) & (u + v <= 1.0)
        heights[inside] = (a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2]))[inside]
    return heights


def _settled_sheet(collider, position, tips: np.ndarray) -> tuple[float, int]:
    """A 2 x 2 sheet pinned at its corners sagging under its weight onto `collider` held at `position` just under
    it: the least height of the sheet over the collider's `tips` (in its frame) and the most contacts any face or
    edge listed. A collider pushed into a face with a pinned corner can outrun the displacement bound, since the
    pin cannot follow it, so the collider holds still and the sheet's weight is the load."""
    positions, triangles = grid_cloth((0.4, 0.4), (2, 2), (-0.2, -0.2, 0.0))
    part = cloth(
        positions,
        triangles,
        DeformableMaterial.cloth(stretch=5e3, damping=2e-3),
        pinned=[0, 2, 6, 8],
    )
    pool, (handle,) = spawned(
        part,
        options=VbdOptions(substeps=10, iterations=10),
        colliders=[collider],
    )
    pool.set_collider_pose(0, 0, position)
    least = np.inf
    listed = 0
    for _ in range(120):
        pool.step(1.0 / 60.0)
        tips_now = tips + np.asarray(position)
        least = min(
            least,
            np.nanmin(
                _height_over(pool.positions(handle), triangles, tips_now)
                - tips_now[:, 2]
            ),
        )
        listed = max(
            listed,
            int(pool.contact_list(handle)[1][handle.count :].max(initial=0)),
        )
    return least, listed


def test_a_collider_corner_does_not_pierce_a_face():
    """A pyramid's tip under a face away from every vertex and edge of the sheet, which sags onto it; only the
    collider vertex against face pair holds it."""
    base = np.array([[x, y, 0.0] for x in (-0.05, 0.05) for y in (-0.05, 0.05)])
    pyramid = convex_collider(np.concatenate([base, [[0.0, 0.0, 0.1]]]))
    tip = np.array([[0.0, 0.0, 0.1]])
    least, listed = _settled_sheet(pyramid, (0.09, -0.06, -0.104), tip)
    assert listed > 0
    assert least > 0.0


def test_a_collider_edge_does_not_cut_through_a_sheet():
    """A square rod turned 45 degrees about its length with its top edge across the sheet between its vertices, its
    ends beyond the sheet, under the sheet, which sags onto it; only the edge against edge pair holds it."""
    turn = (np.cos(np.pi / 8), 0.0, np.sin(np.pi / 8), 0.0)
    bar = box_collider((0.01, 0.3, 0.01))
    top = np.sqrt(2.0) * 0.01
    edge = np.stack(
        [np.full(41, 0.07), np.linspace(-0.19, 0.19, 41), np.full(41, top)],
        axis=1,
    )
    rotation = pose_row(np.zeros(3), turn)[:9].reshape(3, 3)
    bar = ColliderMesh(bar.vertices @ rotation.T, bar.triangles)
    least, listed = _settled_sheet(
        bar, (0.07, 0.0, -0.004 - top), edge - [0.07, 0.0, 0.0]
    )
    assert listed > 0
    assert least > 0.0


def test_a_cable_hangs_over_a_ridge_narrower_than_its_segments():
    """A cable falls across a ridge whose top lies between two of its vertices, so only its segments' contacts
    with the ridge's edges hold it; it comes to rest draped over it with no point of a segment inside."""
    half = (0.01, 0.2, 0.1)
    cable = np.stack(
        [np.linspace(-0.225, 0.225, 10), np.zeros(10), np.full(10, 0.11)],
        axis=1,
    )
    part = rod(
        cable,
        DeformableMaterial.rod(stretch=1e3, bending=1e-4, damping=1e-3),
        drag=2.0,
    )
    options = VbdOptions(substeps=10, iterations=10)
    pool, (handle,) = spawned(
        part, options=options, colliders=[box_collider(half)]
    )
    shares = np.linspace(0.0, 1.0, 21)[:, None, None]
    least = np.inf
    for _ in range(240):
        pool.step(1.0 / 60.0)
        x = pool.positions(handle)
        points = (x[:-1] + shares * (x[1:] - x[:-1])).reshape(-1, 3)
        least = min(least, _box_distance(points, (0.0, 0.0, 0.0), half).min())
    x = pool.positions(handle)
    assert least > 0.0
    # Its middle stays on the ridge and its ends hang down both sides.
    assert x[4:6, 2].min() > half[2]
    assert x[[0, -1], 2].max() < half[2] - 0.1
    assert np.abs(pool.velocities(handle)).max() < 0.02


def test_friction_carries_a_cloth_on_a_moving_platform():
    half = (0.3, 0.3, 0.05)
    part = _sheet((0.2, 0.2), (6, 6), (-0.1, -0.1, 0.054))
    options = VbdOptions(substeps=10, iterations=10, friction=0.5)
    pool, (handle,) = spawned(
        part, options=options, colliders=[box_collider(half)]
    )
    pool.set_collider_pose(0, 0, (0.0, 0.0, 0.0), linear=(0.2, 0.0, 0.0))
    for _ in range(60):
        pool.step(1.0 / 60.0)
    x = pool.positions(handle)
    v = pool.velocities(handle)
    np.testing.assert_allclose(v[:, 0].mean(), 0.2, atol=0.01)
    np.testing.assert_allclose(pool.poses(0)[0, 9], 0.2, atol=1e-9)
    assert x[:, 0].mean() > 0.15
    assert x[:, 2].min() > half[2]


def test_a_team_of_lanes_per_vertex_steps_as_one_lane_does():
    """A team spreads a vertex's items over its lanes and sums them in another order, so a team of 16 follows one
    lane's trajectory to rounding: damped cloth on a box, a tet cube on the ground and a hanging strand, which hold
    every kind of item."""
    runs = []
    for team in (1, 16):
        positions, triangles = grid_cloth(
            (0.3, 0.3), (6, 6), (-0.15, -0.15, 0.204)
        )
        cube, tets = grid_solid(
            (0.1, 0.1, 0.1), (2, 2, 2), origin=(0.3, 0.0, 0.003)
        )
        parts = [
            cloth(
                positions,
                triangles,
                DeformableMaterial.cloth(bending=1e-4, damping=1e-3),
            ),
            solid(
                cube, tets, DeformableMaterial.solid(young=2e4, damping=1e-3)
            ),
            pairs(
                [[0.35, 0.05, 0.3], [0.35, 0.05, 0.25]],
                DeformableMaterial.rod(stretch=10.0),
            ),
        ]
        options = VbdOptions(substeps=4, iterations=4, team=team)
        pool, handles = spawned(
            parts,
            options=options,
            colliders=[box_collider((0.1, 0.1, 0.1))],
            ground=Plane(),
        )
        pool.set_collider_pose(0, 0, (0.0, 0.0, 0.1))
        for _ in range(8):
            pool.step(1.0 / 60.0)
        vertices = surfaces = 0
        for handle in handles:
            counts = pool.contact_list(handle)[1]
            vertices += counts[: handle.count].sum()
            surfaces += counts[handle.count :].sum()
        assert vertices > 0 and surfaces > 0
        runs.append(np.concatenate([pool.positions(h) for h in handles]))
    assert np.abs(runs[0] - runs[1]).max() < 1e-9


@pytest.mark.parametrize("real", [vd.f64, vd.f32])
def test_a_box_carries_the_weight_of_the_cloth_draped_on_it(real):
    """Settled, the contact impulse on the box over a step is the cloth's weight over it, its torque about the
    box's center zero by symmetry; a collider the cloth does not touch carries nothing. The impulse is the contact
    forces where the sweeps stop, so it reaches the weight as the drape comes to rest."""
    half = (0.1, 0.1, 0.1)
    part = _sheet((0.5, 0.5), (10, 10), (-0.25, -0.25, 0.25), drag=1.0)
    options = VbdOptions(substeps=10, iterations=10, reactions=True)
    pool, (handle,) = spawned(
        part,
        real=real,
        options=options,
        colliders=[box_collider(half), sphere_collider(0.05, 40)],
    )
    pool.set_collider_pose(0, 0, (0.0, 0.0, 0.1))
    pool.set_collider_pose(0, 1, (1.0, 0.0, 0.0))
    dt = 1.0 / 60.0
    for _ in range(240):
        pool.step(dt)
    reactions = pool.collider_reactions(0)
    weight = _weight_impulse(pool, handle, dt)
    np.testing.assert_allclose(
        reactions[0, 3:6], weight, rtol=0.0, atol=0.015 * -weight[2]
    )
    assert np.abs(reactions[0, 0:3]).max() < 2e-3 * -weight[2]
    assert np.all(reactions[1] == 0.0)


def test_colliders_set_at_run_time_into_spare_capacity_step_as_a_fitted_world_does():
    """The substep cooks for a capacity, so colliders and responding bodies swap in at run time: a world with room
    for more, built with one set of colliders and given another, steps a sheet falling onto them bit for bit as a
    world built for exactly the second set."""
    part = _sheet((0.3, 0.3), (6, 6), (-0.15, -0.15, 0.15), drag=1.0)
    options = VbdOptions(substeps=4, iterations=6, reactions=True)
    box, sphere = box_collider((0.1, 0.1, 0.05)), sphere_collider(0.04, 40)
    spare = ColliderCapacity(colliders=4, vertices=200, triangles=400, bodies=3)

    def run(pool, handle, count: int) -> np.ndarray:
        pool.set_collider_pose(0, 0, (0.0, 0.0, 0.05))
        if count > 1:
            pool.set_collider_pose(0, 1, (0.1, 0.1, 0.12))
        pool.set_body(0, 0, 0.2, 1e-3 * np.eye(3), (0.0, 0.0, 0.05))
        for _ in range(30):
            pool.step(1.0 / 60.0)
        return np.concatenate(
            [
                pool.positions(handle).ravel(),
                pool.collider_reactions(0)[:count].ravel(),
                pool.body_rows(0)[0],
            ]
        )

    cases = (([box, sphere], [[0, 1]]), ([box], [[0]]))
    for (meshes, bodies), (first, first_bodies) in zip(
        cases, cases[::-1], strict=True
    ):
        roomy, (roomy_handle,) = spawned(
            part,
            options=options,
            colliders=first,
            bodies=first_bodies,
            capacity=spare,
        )
        roomy.set_colliders(0, meshes, bodies)
        fitted, (fitted_handle,) = spawned(
            part, options=options, colliders=meshes, bodies=bodies
        )
        np.testing.assert_array_equal(
            run(roomy, roomy_handle, len(meshes)),
            run(fitted, fitted_handle, len(meshes)),
        )
    with pytest.raises(ValueError):
        roomy.set_colliders(0, [box] * 5)


def test_an_off_center_load_turns_the_collider_it_rests_on():
    """A sheet at rest on a slab away from the slab's origin: the torque about the origin is the lever from it to
    the sheet's center times the sheet's weight."""
    half = (0.4, 0.4, 0.05)
    part = _sheet((0.2, 0.2), (6, 6), (-0.1, -0.1, 0.054), drag=1.0)
    options = VbdOptions(substeps=10, iterations=10, reactions=True)
    pool, (handle,) = spawned(
        part, options=options, colliders=[box_collider(half)]
    )
    origin = np.array([0.15, -0.1, 0.0])
    pool.set_collider_pose(0, 0, origin)
    dt = 1.0 / 60.0
    for _ in range(60):
        pool.step(dt)
    reactions = pool.collider_reactions(0)[0]
    weight = _weight_impulse(pool, handle, dt)
    lever = pool.positions(handle).mean(axis=0) - origin
    np.testing.assert_allclose(
        reactions[3:6], weight, rtol=0.0, atol=0.01 * -weight[2]
    )
    np.testing.assert_allclose(
        reactions[0:3],
        np.cross(lever, weight),
        rtol=0.0,
        atol=0.01 * -weight[2] * 0.2,
    )


def _turn(axis, angle) -> np.ndarray:
    axis = np.asarray(axis, dtype=np.float64) / np.linalg.norm(axis)
    cross = np.array(
        [
            [0.0, -axis[2], axis[1]],
            [axis[2], 0.0, -axis[0]],
            [-axis[1], axis[0], 0.0],
        ]
    )
    return (
        np.eye(3)
        + np.sin(angle) * cross
        + (1.0 - np.cos(angle)) * cross @ cross
    )


def test_an_attachment_pulls_its_vertex_to_its_point_where_the_collider_ends_the_substep():
    """A rod's ends attached to a turning, moving box at their spawn places in its frame: each end's record targets
    that point where the box ends the substep, and released they hold nothing."""
    points = np.array([[0.5, 0.0, 0.0], [0.0, 0.6, 0.1], [0.2, 0.2, 0.7]])
    orientation = (
        np.cos(0.3),
        np.sin(0.3) / np.sqrt(2.0),
        0.0,
        np.sin(0.3) / np.sqrt(2.0),
    )
    position, linear, angular = (
        np.array([0.1, 0.2, 0.3]),
        np.array([1.0, -2.0, 0.5]),
        np.array([3.0, 0.0, -4.0]),
    )
    part = rod(points, holds=[Hold([0], 0, 300.0), Hold([2], 0, 500.0)])
    pool = pool_for(
        [part], colliders=[box_collider((0.02, 0.02, 0.02))], gravity=NO_GRAVITY
    )
    pool.set_collider_pose(0, 0, position, orientation, linear, angular)
    (handle,) = spawn_all(pool, [part])
    pool.predict(H)
    pool.detect()
    records, counts, _ = pool.contact_list(handle)
    rotation = pose_row(position, orientation)[:9].reshape(3, 3)
    held = (points[[0, 2]] - position) @ rotation
    end = _turn(angular, np.linalg.norm(angular) * H) @ rotation
    targets = held @ end.T + position + H * linear
    for vertex, target, stiffness in zip(
        (0, 2), targets, (300.0, 500.0), strict=True
    ):
        record = records[vertex, counts[vertex] - 1]
        assert record[CONTACT_KIND] == ATTACHMENT
        np.testing.assert_allclose(
            record[CONTACT_A : CONTACT_A + 3], target, atol=1e-12
        )
        assert record[CONTACT_B] == stiffness
    assert counts[1] == 0
    energies, gradients = pool.contact_terms(handle)
    np.testing.assert_allclose(
        gradients[0], 300.0 * (points[0] - targets[0]), rtol=1e-12
    )
    np.testing.assert_allclose(
        energies[2], 250.0 * np.sum((points[2] - targets[1]) ** 2), rtol=1e-12
    )
    pool.release(handle)
    pool.detect()
    assert pool.contact_list(handle)[1][: handle.count].sum() == 0
    with pytest.raises(ValueError):
        pool.spawn(0, replace(part, holds=[Hold([1], None, 10.0)]))


def test_a_sheet_hangs_from_a_moving_box_by_its_corners():
    """Settled, the box carries the sheet's weight through the attachments with no torque about its center by
    symmetry; moving, it carries the sheet along; released, the attachments let it fall."""
    corners = [0, 6, 42, 48]
    center = np.array([0.0, 0.0, 0.3])
    part = _sheet(
        (0.2, 0.2),
        (6, 6),
        (-0.1, -0.1, 0.0),
        holds=[Hold(corners, 0, 1.0e4)],
        drag=2.0,
    )
    options = VbdOptions(substeps=10, iterations=10, reactions=True)
    pool = pool_for(
        [part], options=options, colliders=[box_collider((0.02, 0.02, 0.02))]
    )
    pool.set_collider_pose(0, 0, center)
    (handle,) = spawn_all(pool, [part])
    dt = 1.0 / 60.0
    for _ in range(180):
        pool.step(dt)
    reactions = pool.collider_reactions(0)[0]
    weight = _weight_impulse(pool, handle, dt)
    np.testing.assert_allclose(
        reactions[3:6], weight, rtol=0.0, atol=0.01 * -weight[2]
    )
    assert np.abs(reactions[0:3]).max() < 1e-3 * -weight[2]
    assert pool.contact_list(handle)[1][: handle.count].sum() == len(corners)
    sagged = pool.positions(handle)[24, 2]
    assert -0.1 < sagged < -0.002
    pool.set_collider_pose(0, 0, center, linear=(0.3, 0.0, 0.0))
    for _ in range(60):
        pool.step(dt)
    np.testing.assert_allclose(
        pool.velocities(handle)[:, 0].mean(), 0.3, atol=0.02
    )
    held = pool.positions(handle)[corners] - (pool.poses(0)[0, 9:12] - center)
    np.testing.assert_allclose(held[:, :2], part.rest[corners, :2], atol=2e-3)
    pool.release(handle)
    for _ in range(10):
        pool.step(dt)
    assert pool.velocities(handle)[:, 2].mean() < -0.5
    assert np.all(pool.collider_reactions(0)[0] == 0.0)

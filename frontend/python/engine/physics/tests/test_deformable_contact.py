"""Offset Geometric Contact of deformables against colliders and the ground (deformable_contact.py)."""

from __future__ import annotations

import numpy as np
import pytest
import vernon_dsl as vd
from engine.physics.deformable_contact import (
    ATTACHMENT,
    BOUND_SHARE,
    CONTACT_A,
    CONTACT_B,
    CONTACT_KIND,
    FEATURE_EDGE,
    FEATURE_FACE,
    Attachment,
    ColliderCapacity,
    ColliderMesh,
    box_collider,
    convex_collider,
    cook_colliders,
    pose_row,
    sphere_collider,
)
from engine.physics.deformable_cook import (
    ClothMaterial,
    DeformableBuilder,
    RodMaterial,
    SolidMaterial,
    SpringMaterial,
    grid_cloth,
    grid_solid,
)
from engine.physics.template import GRAVITY
from engine.physics.vbd import DeformableWorld, VbdOptions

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


def _particle_world(
    points: np.ndarray, colliders, options: VbdOptions, real=vd.f64
) -> DeformableWorld:
    builder = DeformableBuilder()
    builder.add_particles(points, 0.01)
    return DeformableWorld(builder.build(), real, options, colliders)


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
    """Points within the contact radius of a box turned and moved off the origin: each lists exactly one feature,
    whose distance is the point's distance to the box, and its bound is its share of that distance."""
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
    points = points[(distance > 1e-4) & (distance < radius - 1e-4)][:500]
    distance = _box_distance(points, center, half, rotation)
    options = VbdOptions(
        gravity=(0.0, 0.0, 0.0),
        ground=None,
        contact_radius=radius,
        contact_query=0.05,
    )
    world = _particle_world(points, [box_collider(half)], options)
    world.set_collider_pose(0, center, orientation)
    world.predict(H)
    world.detect()
    records, counts, bounds = world.contact_list()
    np.testing.assert_array_equal(counts, 1)
    np.testing.assert_allclose(
        _record_distances(records[:, 0], points), distance, atol=1e-12
    )
    np.testing.assert_allclose(bounds, BOUND_SHARE * distance, atol=1e-12)
    kinds = np.bincount(records[:, 0, CONTACT_KIND].astype(int), minlength=3)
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
    points = np.concatenate([points, [[0.5, 0.5, 0.004], [0.5, 0.6, 0.015]]])
    options = VbdOptions(
        gravity=(0.0, 0.0, 0.0), contact_radius=radius, contact_stiffness=1e3
    )
    world = _particle_world(points, [box_collider(half)], options)
    world.set_collider_pose(0, center)
    world.predict(H)
    world.detect()
    _, counts, _ = world.contact_list()
    assert np.all(counts >= 1)
    energies, gradients = world.contact_terms(points)
    assert np.all(energies > 0.0)
    step = 1e-7
    for axis in range(3):
        plus = points.copy()
        plus[:, axis] += step
        minus = points.copy()
        minus[:, axis] -= step
        difference = (
            world.contact_terms(plus)[0] - world.contact_terms(minus)[0]
        ) / (2 * step)
        np.testing.assert_allclose(
            gradients[:, axis],
            difference,
            rtol=1e-5,
            atol=1e-6 * np.abs(gradients).max(),
        )


def _sheet(size, cells, origin, material=None):
    positions, triangles = grid_cloth(size, cells, origin)
    builder = DeformableBuilder()
    builder.add_cloth(
        positions, triangles, material or ClothMaterial(damping=2e-3)
    )
    return builder.build()


def test_the_incremental_potential_decreases_every_iteration_in_contact():
    """A scattered sheet lying within the contact radius of a box's top, without friction: each bounded, backtracked
    sweep lowers the substep's potential, offset energies included."""
    cooked = _sheet(
        (0.3, 0.3), (8, 8), (-0.15, -0.15, 0.106), ClothMaterial(bending=1e-4)
    )
    options = VbdOptions(
        substeps=1, iterations=1, ground=None, friction=0.0, contact_radius=0.01
    )
    world = DeformableWorld(
        cooked, vd.f64, options, [box_collider((0.1, 0.1, 0.1))]
    )
    rng = np.random.default_rng(13)
    world.positions = cooked.positions + 0.003 * rng.normal(
        size=cooked.positions.shape
    )
    world.predict(H * 10)
    world.detect()
    assert world.contact_list()[1].sum() > 20
    potentials = [world.potential()]
    for _ in range(30):
        world.sweep()
        potentials.append(world.potential())
    potentials = np.array(potentials)
    assert np.all(np.diff(potentials) <= 1e-12 * np.abs(potentials).max()), (
        potentials
    )
    assert potentials[-1] < potentials[0]


@pytest.mark.parametrize("real", [vd.f64, vd.f32])
def test_a_cloth_drapes_over_a_box_without_entering_it(real):
    half = (0.1, 0.1, 0.1)
    cooked = _sheet((0.5, 0.5), (16, 16), (-0.25, -0.25, 0.25))
    options = VbdOptions(substeps=10, iterations=10, ground=None, drag=1.0)
    world = DeformableWorld(cooked, real, options, [box_collider(half)])
    world.set_collider_pose(0, (0.0, 0.0, 0.1))
    nearest = np.inf
    for _ in range(90):
        world.step(1.0 / 60.0)
        nearest = min(
            nearest, _box_distance(world.positions, (0.0, 0.0, 0.1), half).min()
        )
    x = world.positions
    assert np.all(np.isfinite(x))
    assert nearest > 0.0
    center = 8 * 17 + 8
    # It lies on the top within the contact radius and its corners hang down the sides.
    assert 0.2 < x[center, 2] < 0.2 + options.contact_radius
    assert x[[0, 16, 16 * 17, 16 * 17 + 16], 2].max() < 0.1


def test_a_fast_cloth_does_not_pass_through_a_thin_plate():
    """At 10 m/s a vertex crosses the 4 mm plate in under a substep; the bound stops it at the surface."""
    half = (0.4, 0.4, 0.002)
    cooked = _sheet((0.3, 0.3), (10, 10), (-0.15, -0.15, 0.1))
    options = VbdOptions(
        substeps=10, iterations=10, ground=None, contact_query=0.05
    )
    world = DeformableWorld(cooked, vd.f64, options, [box_collider(half)])
    world.state.v[0 : cooked.particles] = np.tile(
        [0.0, 0.0, -10.0], (cooked.particles, 1)
    )
    lowest = np.inf
    for _ in range(30):
        world.step(1.0 / 60.0)
        lowest = min(lowest, world.positions[:, 2].min())
    assert lowest > half[2]
    assert np.abs(world.positions[:, 2] - half[2]).max() < 0.02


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


def _pushed_sheet(
    collider, start, tips: np.ndarray, steps: int
) -> tuple[float, int]:
    """A 2 x 2 sheet pinned at its corners with `collider` rising into it from `start` at 0.5 m/s: the least height
    of the sheet over the collider's `tips` (in its frame) and the most contacts any face or edge listed."""
    positions, triangles = grid_cloth((0.4, 0.4), (2, 2), (-0.2, -0.2, 0.0))
    builder = DeformableBuilder()
    builder.add_cloth(
        positions,
        triangles,
        ClothMaterial(stretch=5e3, damping=2e-3),
        pinned=[0, 2, 6, 8],
    )
    cooked = builder.build()
    world = DeformableWorld(
        cooked,
        vd.f64,
        VbdOptions(substeps=10, iterations=10, ground=None),
        [collider],
    )
    world.set_collider_pose(0, start, linear=(0.0, 0.0, 0.5))
    least = np.inf
    listed = 0
    for _ in range(steps):
        world.step(1.0 / 60.0)
        tips_now = tips + world.poses[0, 9:12]
        least = min(
            least,
            np.nanmin(
                _height_over(world.positions, triangles, tips_now)
                - tips_now[:, 2]
            ),
        )
        listed = max(
            listed,
            int(world.contact_list()[1][cooked.particles :].max(initial=0)),
        )
    return least, listed


def test_a_collider_corner_does_not_pierce_a_face():
    """A pyramid's tip rises into a face away from every vertex and edge of the sheet; only the collider vertex
    against face pair holds it."""
    base = np.array([[x, y, 0.0] for x in (-0.05, 0.05) for y in (-0.05, 0.05)])
    pyramid = convex_collider(np.concatenate([base, [[0.0, 0.0, 0.1]]]))
    tip = np.array([[0.0, 0.0, 0.1]])
    least, listed = _pushed_sheet(pyramid, (0.09, -0.06, -0.12), tip, 24)
    assert listed > 0
    assert least > 0.0


def test_a_collider_edge_does_not_cut_through_a_sheet():
    """A square rod turned 45 degrees about its length rises with its top edge across the sheet between its
    vertices, its ends beyond the sheet; only the edge against edge pair holds it."""
    turn = (np.cos(np.pi / 8), 0.0, np.sin(np.pi / 8), 0.0)
    rod = box_collider((0.01, 0.3, 0.01))
    top = np.sqrt(2.0) * 0.01
    edge = np.stack(
        [np.full(41, 0.07), np.linspace(-0.19, 0.19, 41), np.full(41, top)],
        axis=1,
    )
    rotation = pose_row(np.zeros(3), turn)[:9].reshape(3, 3)
    rod = ColliderMesh(rod.vertices @ rotation.T, rod.triangles)
    least, listed = _pushed_sheet(
        rod, (0.07, 0.0, -0.05), edge - [0.07, 0.0, 0.0], 18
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
    builder = DeformableBuilder()
    builder.add_rod(cable, RodMaterial(stretch=1e3, bending=1e-4, damping=1e-3))
    options = VbdOptions(substeps=10, iterations=10, ground=None, drag=2.0)
    world = DeformableWorld(
        builder.build(), vd.f64, options, [box_collider(half)]
    )
    shares = np.linspace(0.0, 1.0, 21)[:, None, None]
    least = np.inf
    for _ in range(240):
        world.step(1.0 / 60.0)
        x = world.positions
        points = (x[:-1] + shares * (x[1:] - x[:-1])).reshape(-1, 3)
        least = min(least, _box_distance(points, (0.0, 0.0, 0.0), half).min())
    x = world.positions
    assert least > 0.0
    # Its middle stays on the ridge and its ends hang down both sides.
    assert x[4:6, 2].min() > half[2]
    assert x[[0, -1], 2].max() < half[2] - 0.1
    assert np.abs(world.velocities).max() < 0.02


def test_friction_carries_a_cloth_on_a_moving_platform():
    half = (0.3, 0.3, 0.05)
    cooked = _sheet((0.2, 0.2), (6, 6), (-0.1, -0.1, 0.054))
    options = VbdOptions(substeps=10, iterations=10, ground=None, friction=0.5)
    world = DeformableWorld(cooked, vd.f64, options, [box_collider(half)])
    world.set_collider_pose(0, (0.0, 0.0, 0.0), linear=(0.2, 0.0, 0.0))
    for _ in range(60):
        world.step(1.0 / 60.0)
    x = world.positions
    v = world.velocities
    np.testing.assert_allclose(v[:, 0].mean(), 0.2, atol=0.01)
    np.testing.assert_allclose(world.poses[0, 9], 0.2, atol=1e-9)
    assert x[:, 0].mean() > 0.15
    assert x[:, 2].min() > half[2]


def test_a_team_of_lanes_per_vertex_steps_as_one_lane_does():
    """A team spreads a vertex's items over its lanes and sums them in another order, so a team of 16 follows one
    lane's trajectory to rounding: damped cloth on a box, a tet cube on the ground and a spring to a free particle,
    which hold every kind of item."""
    runs = []
    for team in (1, 16):
        builder = DeformableBuilder()
        positions, triangles = grid_cloth(
            (0.3, 0.3), (6, 6), (-0.15, -0.15, 0.204)
        )
        builder.add_cloth(
            positions, triangles, ClothMaterial(bending=1e-4, damping=1e-3)
        )
        cube, tets = grid_solid(
            (0.1, 0.1, 0.1), (2, 2, 2), origin=(0.3, 0.0, 0.003)
        )
        first = builder.add_solid(
            cube, tets, SolidMaterial(young=2e4, damping=1e-3)
        )
        particle = builder.add_particles([[0.35, 0.05, 0.3]], 0.01)
        builder.add_springs(
            [[first + 26, particle]], SpringMaterial(stiffness=100.0)
        )
        options = VbdOptions(substeps=4, iterations=4, team=team)
        world = DeformableWorld(
            builder.build(), vd.f64, options, [box_collider((0.1, 0.1, 0.1))]
        )
        world.set_collider_pose(0, (0.0, 0.0, 0.1))
        for _ in range(8):
            world.step(1.0 / 60.0)
        counts = world.contact_list()[1]
        assert (
            counts[: world.layout.particles].sum() > 0
            and counts[world.layout.particles :].sum() > 0
        )
        runs.append(world.positions)
    assert np.abs(runs[0] - runs[1]).max() < 1e-9


def _weight_impulse(cooked, dt: float) -> np.ndarray:
    return np.array(
        [0.0, 0.0, -GRAVITY * dt * (1.0 / cooked.inverse_mass).sum()]
    )


@pytest.mark.parametrize("real", [vd.f64, vd.f32])
def test_a_box_carries_the_weight_of_the_cloth_draped_on_it(real):
    """Settled, the contact impulse on the box over a step is the cloth's weight over it, its torque about the
    box's center zero by symmetry; a collider the cloth does not touch carries nothing. The impulse is the contact
    forces where the sweeps stop, so it reaches the weight as the drape comes to rest."""
    half = (0.1, 0.1, 0.1)
    cooked = _sheet((0.5, 0.5), (10, 10), (-0.25, -0.25, 0.25))
    options = VbdOptions(
        substeps=10, iterations=10, ground=None, drag=1.0, reactions=True
    )
    world = DeformableWorld(
        cooked, real, options, [box_collider(half), sphere_collider(0.05, 40)]
    )
    world.set_collider_pose(0, (0.0, 0.0, 0.1))
    world.set_collider_pose(1, (1.0, 0.0, 0.0))
    dt = 1.0 / 60.0
    for _ in range(240):
        world.step(dt)
    reactions = world.reactions.to_numpy()[:2].astype(np.float64)
    weight = _weight_impulse(cooked, dt)
    np.testing.assert_allclose(
        reactions[0, 3:6], weight, rtol=0.0, atol=0.015 * -weight[2]
    )
    assert np.abs(reactions[0, 0:3]).max() < 2e-3 * -weight[2]
    assert np.all(reactions[1] == 0.0)


def test_colliders_set_at_run_time_into_spare_capacity_step_as_a_fitted_world_does():
    """The substep cooks for a capacity, so colliders and responding bodies swap in at run time: a world with room
    for more, built with one set of colliders and given another, steps a sheet falling onto them bit for bit as a
    world built for exactly the second set."""
    cooked = _sheet((0.3, 0.3), (6, 6), (-0.15, -0.15, 0.15))
    options = VbdOptions(
        substeps=4, iterations=6, ground=None, drag=1.0, reactions=True
    )
    box, sphere = box_collider((0.1, 0.1, 0.05)), sphere_collider(0.04, 40)
    spare = ColliderCapacity(colliders=4, vertices=200, triangles=400, bodies=3)

    def run(world: DeformableWorld, count: int) -> np.ndarray:
        world.set_collider_pose(0, (0.0, 0.0, 0.05))
        if count > 1:
            world.set_collider_pose(1, (0.1, 0.1, 0.12))
        world.set_body(0, 0.2, 1e-3 * np.eye(3), (0.0, 0.0, 0.05))
        for _ in range(30):
            world.step(1.0 / 60.0)
        return np.concatenate(
            [
                world.positions.ravel(),
                world.reactions.to_numpy()[:count].ravel(),
                world.body_rows[0],
            ]
        )

    cases = (([box, sphere], [[0, 1]]), ([box], [[0]]))
    for (meshes, bodies), (first, first_bodies) in zip(
        cases, cases[::-1], strict=True
    ):
        roomy = DeformableWorld(
            cooked, vd.f64, options, first, (), first_bodies, spare
        )
        roomy.set_colliders(meshes, bodies)
        fitted = DeformableWorld(cooked, vd.f64, options, meshes, (), bodies)
        np.testing.assert_array_equal(
            run(roomy, len(meshes)), run(fitted, len(meshes))
        )
    with pytest.raises(ValueError):
        roomy.set_colliders([box] * 5)


def test_an_off_center_load_turns_the_collider_it_rests_on():
    """A sheet at rest on a slab away from the slab's origin: the torque about the origin is the lever from it to
    the sheet's center times the sheet's weight."""
    half = (0.4, 0.4, 0.05)
    cooked = _sheet((0.2, 0.2), (6, 6), (-0.1, -0.1, 0.054))
    options = VbdOptions(
        substeps=10, iterations=10, ground=None, drag=1.0, reactions=True
    )
    world = DeformableWorld(cooked, vd.f64, options, [box_collider(half)])
    origin = np.array([0.15, -0.1, 0.0])
    world.set_collider_pose(0, origin)
    dt = 1.0 / 60.0
    for _ in range(60):
        world.step(dt)
    reactions = world.reactions.to_numpy()[0]
    weight = _weight_impulse(cooked, dt)
    lever = world.positions.mean(axis=0) - origin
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
    points = np.array([[0.5, 0.0, 0.0], [0.0, 0.6, 0.1], [0.2, 0.2, 0.7]])
    held = np.array([[0.1, 0.0, 0.0], [0.0, -0.1, 0.05]])
    attachments = [
        Attachment(0, 0, tuple(held[0]), 300.0),
        Attachment(2, 0, tuple(held[1]), 500.0),
    ]
    options = VbdOptions(gravity=(0.0, 0.0, 0.0), ground=None)
    builder = DeformableBuilder()
    builder.add_particles(points, 0.01)
    world = DeformableWorld(
        builder.build(),
        vd.f64,
        options,
        [box_collider((0.02, 0.02, 0.02))],
        attachments,
    )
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
    world.set_collider_pose(0, position, orientation, linear, angular)
    world.predict(H)
    world.detect()
    records, counts, _ = world.contact_list()
    rotation = pose_row(position, orientation)[:9].reshape(3, 3)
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
    energies, gradients = world.contact_terms()
    np.testing.assert_allclose(
        gradients[0], 300.0 * (points[0] - targets[0]), rtol=1e-12
    )
    np.testing.assert_allclose(
        energies[2], 250.0 * np.sum((points[2] - targets[1]) ** 2), rtol=1e-12
    )
    world.set_attachment(1, None)
    world.detect()
    assert world.contact_list()[1][2] == 0
    with pytest.raises(ValueError):
        world.set_attachment(1, Attachment(0, 0, (0.0, 0.0, 0.0)))


def test_a_sheet_hangs_from_a_moving_box_by_its_corners():
    """Settled, the box carries the sheet's weight through the attachments with no torque about its center by
    symmetry; moving, it carries the sheet along; emptied, the attachments let it fall."""
    cooked = _sheet((0.2, 0.2), (6, 6), (-0.1, -0.1, 0.0))
    corners = [0, 6, 42, 48]
    center = np.array([0.0, 0.0, 0.3])
    attachments = [
        Attachment(v, 0, tuple(cooked.positions[v] - center), 1.0e4)
        for v in corners
    ]
    options = VbdOptions(
        substeps=10, iterations=10, ground=None, drag=2.0, reactions=True
    )
    world = DeformableWorld(
        cooked, vd.f64, options, [box_collider((0.02, 0.02, 0.02))], attachments
    )
    world.set_collider_pose(0, center)
    dt = 1.0 / 60.0
    for _ in range(180):
        world.step(dt)
    reactions = world.reactions.to_numpy()[0]
    weight = _weight_impulse(cooked, dt)
    np.testing.assert_allclose(
        reactions[3:6], weight, rtol=0.0, atol=0.01 * -weight[2]
    )
    assert np.abs(reactions[0:3]).max() < 1e-3 * -weight[2]
    assert world.contact_list()[1][: cooked.particles].sum() == len(corners)
    sagged = world.positions[24, 2]
    assert -0.1 < sagged < -0.002
    world.set_collider_pose(0, center, linear=(0.3, 0.0, 0.0))
    for _ in range(60):
        world.step(dt)
    np.testing.assert_allclose(world.velocities[:, 0].mean(), 0.3, atol=0.02)
    held = world.positions[corners] - (world.poses[0, 9:12] - center)
    np.testing.assert_allclose(
        held[:, :2], cooked.positions[corners, :2], atol=2e-3
    )
    for k in range(len(corners)):
        world.set_attachment(k, None)
    for _ in range(10):
        world.step(dt)
    assert world.velocities[:, 2].mean() < -0.5
    assert np.all(world.reactions.to_numpy()[0] == 0.0)

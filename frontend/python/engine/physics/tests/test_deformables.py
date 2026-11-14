"""Deformables: the particle DoF kind, element kinds, cooking and Vertex Block Descent (vbd.py)."""

from __future__ import annotations

import numpy as np
import pytest
import vernon_dsl as vd
from engine.physics.deformable_cook import (
    HINGES,
    KINDS,
    RODS,
    SPRINGS,
    TETS,
    TRIANGLES,
    ClothMaterial,
    DeformableBuilder,
    RodMaterial,
    SolidMaterial,
    SpringMaterial,
    grid_cloth,
    grid_solid,
)
from engine.physics.elements import TET_INVERSE
from engine.physics.model import Plane
from engine.physics.template import GRAVITY
from engine.physics.vbd import DeformableWorld, VbdOptions

NO_GROUND = VbdOptions(gravity=(0.0, 0.0, 0.0), ground=None)


def _curved_cloth(radius: float = 0.3):
    """A sheet bent around a cylinder along y, isometric to the flat sheet, so its hinges rest at nonzero angles."""
    positions, triangles = grid_cloth((0.3, 0.2), (6, 4))
    angle = positions[:, 0] / radius
    bent = np.stack(
        [
            radius * np.sin(angle),
            positions[:, 1],
            radius * (1.0 - np.cos(angle)),
        ],
        axis=1,
    )
    return bent, triangles


def _mixed_scene() -> DeformableBuilder:
    """Curved cloth, a tet box, springs between the box's vertices and to free particles, a straight rod and a rod
    resting on an arc."""
    builder = DeformableBuilder()
    builder.add_rod(
        np.stack(
            [np.linspace(0.0, 0.3, 7), np.full(7, -0.2), np.zeros(7)], axis=1
        ),
        RodMaterial(),
    )
    arc = np.linspace(0.0, 1.5, 7)
    builder.add_rod(
        np.stack(
            [0.2 * np.cos(arc), 0.2 * np.sin(arc) - 0.5, 0.1 * arc], axis=1
        ),
        RodMaterial(),
    )
    cloth, triangles = _curved_cloth()
    builder.add_cloth(cloth, triangles, ClothMaterial(bending=1e-3))
    box, tets = grid_solid((0.2, 0.1, 0.1), (2, 1, 1), origin=(0.5, 0.0, 0.0))
    first = builder.add_solid(box, tets, SolidMaterial())
    particle = builder.add_particles([[0.6, 0.3, 0.0], [0.8, 0.3, 0.1]], 0.05)
    builder.add_springs(
        [
            [first, first + 7],
            [first + 2, first + 9],
            [first + 1, particle],
            [particle, particle + 1],
        ],
        SpringMaterial(stiffness=200.0),
    )
    return builder


def _tet_jacobians(cooked, x: np.ndarray) -> np.ndarray:
    tets = cooked.elements[TETS]
    inverse = cooked.records[TETS][:, TET_INVERSE : TET_INVERSE + 9].reshape(
        -1, 3, 3
    )
    columns = np.stack(
        [x[tets[:, k]] - x[tets[:, 0]] for k in (1, 2, 3)], axis=2
    )
    return np.linalg.det(columns @ inverse)


def test_the_coloring_is_proper_and_lists_every_corner():
    cooked = _mixed_scene().build()
    cooked.validate()
    for kind in KINDS:
        vertices = cooked.elements[kind]
        assert vertices.shape[0] > 0, kind
        colors = np.sort(cooked.colors[vertices], axis=1)
        assert np.all(colors[:, 1:] != colors[:, :-1]), kind
    # A hinge joins 4 vertices and a tet 4, so a greedy coloring of these meshes stays small.
    assert cooked.color_count <= 16
    # Interior edges of a 6 x 4 grid: the grid's edges and one diagonal per cell, less the border's edges.
    nx, ny = 6, 4
    assert cooked.elements[HINGES].shape[0] == nx * (ny + 1) + ny * (
        nx + 1
    ) + nx * ny - 2 * (nx + ny)


def test_element_gradients_match_finite_differences_of_their_energies():
    cooked = _mixed_scene().build()
    world = DeformableWorld(cooked, vd.f64, NO_GROUND)
    rng = np.random.default_rng(3)
    x = cooked.positions + 0.01 * rng.normal(size=cooked.positions.shape)
    step = 1e-6
    for kind in KINDS:
        elements = cooked.elements[kind]
        _, gradients, _ = world.element_terms(kind, x)
        for vertex in np.unique(elements)[
            :: max(1, np.unique(elements).size // 8)
        ]:
            rows, corners = np.nonzero(elements == vertex)
            for axis in range(3):
                plus = x.copy()
                plus[vertex, axis] += step
                minus = x.copy()
                minus[vertex, axis] -= step
                difference = (
                    world.element_terms(kind, plus)[0]
                    - world.element_terms(kind, minus)[0]
                ) / (2 * step)
                scale = np.abs(gradients[rows]).max(axis=(1, 2)) + 1e-12
                np.testing.assert_allclose(
                    gradients[rows, corners, axis] / scale,
                    difference[rows] / scale,
                    atol=1e-6,
                    err_msg=kind,
                )


def _gradient_jacobian(world, kind, x, step=1e-6):
    """Per element and corner, the finite-difference derivative of the corner's gradient by its own position. A
    color's vertices share no element, so they move together and each element sees one corner move."""
    cooked = world.cooked
    elements = cooked.elements[kind]
    jacobian = np.zeros((*elements.shape, 3, 3))
    moving = np.zeros(elements.shape, dtype=bool)
    for color in range(cooked.color_count):
        vertices = cooked.color_vertices[
            cooked.color_offsets[color] : cooked.color_offsets[color + 1]
        ]
        moved = np.isin(elements, vertices)
        moving |= moved
        for axis in range(3):
            plus = x.copy()
            minus = x.copy()
            plus[vertices, axis] += step
            minus[vertices, axis] -= step
            difference = (
                world.element_terms(kind, plus)[1]
                - world.element_terms(kind, minus)[1]
            ) / (2 * step)
            jacobian[..., axis] = np.where(
                moved[..., None], difference, jacobian[..., axis]
            )
    assert moving.all()
    return jacobian


def test_hessian_blocks_are_psd_and_exact_where_the_energy_is_convex():
    builder = _mixed_scene()
    cooked = builder.build()
    world = DeformableWorld(cooked, vd.f64, NO_GROUND)
    rng = np.random.default_rng(5)
    rest = cooked.positions
    for kind in KINDS:
        _, _, blocks = world.element_terms(
            kind, rest + 0.02 * rng.normal(size=rest.shape)
        )
        eigenvalues = np.linalg.eigvalsh(blocks)
        assert np.all(eigenvalues >= -1e-9 * np.abs(eigenvalues).max()), kind
        np.testing.assert_allclose(
            blocks, blocks.swapaxes(-1, -2), atol=1e-12 * np.abs(blocks).max()
        )
    # Tet blocks are exact at any deformation, inverted included.
    deformed = rest + 0.03 * rng.normal(size=rest.shape)
    _, _, blocks = world.element_terms(TETS, deformed)
    expected = _gradient_jacobian(world, TETS, deformed)
    np.testing.assert_allclose(
        blocks, expected, atol=1e-6 * np.abs(expected).max()
    )
    # Stretched, the membrane's and the springs' exact blocks are PSD, so the projection keeps them.
    stretched = rest * 1.1
    for kind in (TRIANGLES, SPRINGS):
        _, _, blocks = world.element_terms(kind, stretched)
        expected = _gradient_jacobian(world, kind, stretched)
        np.testing.assert_allclose(
            blocks, expected, atol=1e-6 * np.abs(expected).max(), err_msg=kind
        )
    # At the rest angle the hinge's Gauss-Newton block is its exact block.
    _, _, blocks = world.element_terms(HINGES, rest)
    expected = _gradient_jacobian(world, HINGES, rest)
    np.testing.assert_allclose(
        blocks, expected, atol=1e-6 * np.abs(expected).max()
    )


def test_a_straight_rods_bend_block_is_exact_at_rest():
    builder = DeformableBuilder()
    builder.add_rod(
        np.stack([np.linspace(0.0, 0.3, 7), np.zeros(7), np.zeros(7)], axis=1),
        RodMaterial(),
    )
    cooked = builder.build()
    world = DeformableWorld(cooked, vd.f64, NO_GROUND)
    _, _, blocks = world.element_terms(RODS, cooked.positions)
    expected = _gradient_jacobian(world, RODS, cooked.positions)
    np.testing.assert_allclose(
        blocks, expected, atol=1e-6 * np.abs(expected).max()
    )


def test_a_cantilevered_cable_sags_as_an_euler_bernoulli_beam():
    """Two pinned vertices clamp a horizontal cable, which sags under its weight to `w L^4 / (8 EI)` at its tip. The
    clamp vertex's bend spans a whole segment of which half lies on the beam, so the discrete sag exceeds the beam's
    by `2 l / L` to first order in the segment length `l`."""
    vertices, length, density, bending = 11, 0.5, 0.05, 0.75
    segment = length / (vertices - 1)
    cable = np.stack(
        [
            np.linspace(-segment, length, vertices + 1),
            np.zeros(vertices + 1),
            np.ones(vertices + 1),
        ],
        axis=1,
    )
    builder = DeformableBuilder()
    builder.add_rod(
        cable,
        RodMaterial(density=density, stretch=1e4, bending=bending),
        pinned=[0, 1],
    )
    world = DeformableWorld(
        builder.build(),
        vd.f64,
        VbdOptions(substeps=10, iterations=20, ground=None, drag=5.0),
    )
    for _ in range(120):
        world.step(1.0 / 60.0)
    beam = density * GRAVITY * length**4 / (8.0 * bending)
    np.testing.assert_allclose(
        1.0 - world.positions[-1, 2],
        beam * (1.0 + 2.0 * segment / length),
        rtol=0.01,
    )


@pytest.mark.parametrize(
    ("real", "tolerance"), [(vd.f64, 1e-12), (vd.f32, 1e-5)]
)
def test_a_rest_shape_stays_at_rest(real, tolerance):
    cooked = _mixed_scene().build()
    world = DeformableWorld(
        cooked,
        real,
        VbdOptions(
            substeps=4, iterations=5, gravity=(0.0, 0.0, 0.0), ground=None
        ),
    )
    for _ in range(10):
        world.step(1.0 / 60.0)
    np.testing.assert_allclose(
        world.positions, cooked.positions, atol=tolerance
    )
    np.testing.assert_allclose(
        world.velocities, 0.0, atol=tolerance * 60.0 * 4.0
    )


def test_the_incremental_potential_decreases_every_iteration():
    """A sheet pinned at one edge with its other vertices scattered by 20% of an edge, compressing much of it, and
    released under gravity: each sweep lowers the substep's incremental potential."""
    positions, triangles = grid_cloth((0.4, 0.4), (8, 8))
    builder = DeformableBuilder()
    builder.add_cloth(
        positions, triangles, ClothMaterial(bending=1e-4), pinned=np.arange(9)
    )
    cooked = builder.build()
    world = DeformableWorld(
        cooked, vd.f64, VbdOptions(substeps=1, iterations=1, ground=None)
    )
    rng = np.random.default_rng(7)
    start = cooked.positions.copy()
    start[9:] += 0.01 * rng.normal(size=start[9:].shape)
    world.positions = start
    world.predict(1.0 / 60.0)
    potentials = [world.potential()]
    for _ in range(30):
        world.sweep()
        potentials.append(world.potential())
    potentials = np.array(potentials)
    assert np.all(np.diff(potentials) <= 1e-12 * np.abs(potentials).max()), (
        potentials
    )
    assert potentials[-1] < potentials[0]


def _drape(real):
    positions, triangles = grid_cloth(
        (0.5, 0.5), (10, 10), origin=(0.0, 0.0, 1.0)
    )
    corners = [10 * 11, 10 * 11 + 10]
    builder = DeformableBuilder()
    builder.add_cloth(
        positions,
        triangles,
        ClothMaterial(density=0.2, stretch=2e3, bending=1e-5, damping=2e-3),
        pinned=corners,
    )
    cooked = builder.build()
    # Its swing about the pinned edge strains nothing, so air drag rather than element damping stills it.
    world = DeformableWorld(
        cooked,
        real,
        VbdOptions(substeps=10, iterations=10, ground=None, drag=3.0),
    )
    speeds = []
    for _ in range(240):
        world.step(1.0 / 60.0)
        speeds.append(np.abs(world.velocities).max())
    return cooked, world, corners, np.array(speeds)


@pytest.mark.parametrize("real", [vd.f64, vd.f32])
def test_a_cloth_pinned_at_two_corners_drapes_and_settles(real):
    cooked, world, corners, speeds = _drape(real)
    x = world.positions
    assert np.all(np.isfinite(x))
    np.testing.assert_allclose(x[corners], cooked.positions[corners], atol=1e-6)
    # It hangs from the pinned edge: the far corners fall close to the sheet's length below it.
    assert x[[0, 10], 2].max() < 1.0 - 0.4
    assert speeds[-1] < 0.02
    assert speeds[-60:].max() < 0.05
    # The membrane holds its length: no edge stretches past 3%.
    triangles = cooked.elements[TRIANGLES]
    edges = np.concatenate(
        [triangles[:, [0, 1]], triangles[:, [1, 2]], triangles[:, [2, 0]]]
    )
    rest = np.linalg.norm(
        np.diff(cooked.positions[edges], axis=1)[:, 0], axis=1
    )
    now = np.linalg.norm(np.diff(x[edges], axis=1)[:, 0], axis=1)
    assert np.max(now / rest) < 1.03


def test_a_free_cloth_falls_onto_the_ground_and_rests_on_it():
    positions, triangles = grid_cloth(
        (0.4, 0.4), (8, 8), origin=(0.0, 0.0, 0.2)
    )
    builder = DeformableBuilder()
    builder.add_cloth(positions, triangles, ClothMaterial(damping=2e-3))
    cooked = builder.build()
    options = VbdOptions(
        substeps=10, iterations=10, ground=Plane(), contact_radius=0.005
    )
    world = DeformableWorld(cooked, vd.f64, options)
    lowest = []
    for _ in range(90):
        world.step(1.0 / 60.0)
        lowest.append(world.positions[:, 2].min())
    x = world.positions
    # Never through the ground, and at rest within the contact radius, where the offset energy carries it.
    assert min(lowest) > 0.0
    assert x[:, 2].max() < options.contact_radius
    np.testing.assert_allclose(x[:, 2], options.contact_radius, atol=1e-3)
    np.testing.assert_allclose(x[:, :2], cooked.positions[:, :2], atol=1e-3)
    assert np.abs(world.velocities).max() < 1e-2


def test_a_soft_cube_falls_bounces_and_settles_without_inverting():
    cube, tets = grid_solid(
        (0.2, 0.2, 0.2), (3, 3, 3), origin=(-0.1, -0.1, 0.4)
    )
    builder = DeformableBuilder()
    builder.add_solid(
        cube,
        tets,
        SolidMaterial(density=500.0, young=2e4, poisson=0.3, damping=1e-3),
    )
    cooked = builder.build()
    options = VbdOptions(
        substeps=10, iterations=10, ground=Plane(), contact_stiffness=1e5
    )
    world = DeformableWorld(cooked, vd.f64, options)
    mass = 1.0 / cooked.inverse_mass
    heights = []
    rises = []
    smallest = np.inf
    for _ in range(180):
        world.step(1.0 / 60.0)
        x = world.positions
        v = world.velocities
        heights.append(np.sum(mass * x[:, 2]) / mass.sum())
        rises.append(np.sum(mass * v[:, 2]) / mass.sum())
        smallest = min(smallest, _tet_jacobians(cooked, x).min())
    assert smallest > 0.0
    touched = int(np.argmax(np.array(heights) < 0.1 + 0.05))
    # After it reaches the ground it moves back up: it bounces.
    assert max(rises[touched:]) > 0.05
    x = world.positions
    assert x[:, 2].min() > 0.0
    assert np.abs(world.velocities).max() < 2e-2
    # It rests on its bottom face, sagging under its weight.
    assert 0.08 < heights[-1] < 0.1 + options.contact_radius
    assert _tet_jacobians(cooked, x).min() > 0.5

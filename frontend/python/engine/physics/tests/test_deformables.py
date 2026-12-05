"""Deformables: the particle DoF kind, element kinds, the spawn and Vertex Block Descent (deformable_pool.py, vbd.py)."""

from __future__ import annotations

import numpy as np
import pytest
import vernon_dsl as vd
from deformable_harness import (
    NO_GRAVITY,
    cloth,
    grid_cloth,
    grid_solid,
    masses,
    rod,
    solid,
    spawned,
)
from engine.physics.deformable_pool import DeformableMaterial
from engine.physics.elements import TET_INVERSE
from engine.physics.ground import Plane
from engine.physics.template import GRAVITY
from engine.physics.vbd import (
    HINGES,
    RODS,
    SOLVE_KINDS,
    SPRINGS,
    TETS,
    TRIANGLES,
    VbdOptions,
)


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


def _mixed_scene():
    """Curved cloth, a tet box, a straight rod, a rod resting on an arc and two two-point strands, together every
    element kind."""
    arc = np.linspace(0.0, 1.5, 7)
    box, tets = grid_solid((0.2, 0.1, 0.1), (2, 1, 1), origin=(0.5, 0.0, 0.0))
    return [
        rod(
            np.stack(
                [np.linspace(0.0, 0.3, 7), np.full(7, -0.2), np.zeros(7)],
                axis=1,
            )
        ),
        rod(
            np.stack(
                [0.2 * np.cos(arc), 0.2 * np.sin(arc) - 0.5, 0.1 * arc], axis=1
            )
        ),
        cloth(*_curved_cloth(), DeformableMaterial.cloth(bending=1e-3)),
        solid(box, tets),
        rod(
            [
                [0.6, 0.3, 0.0],
                [0.8, 0.3, 0.1],
                [0.7, 0.35, 0.0],
                [0.75, 0.4, 0.05],
            ],
            DeformableMaterial.rod(stretch=20.0),
            offsets=[0, 2, 4],
        ),
    ]


def _tet_jacobians(pool, handle, part, x: np.ndarray) -> np.ndarray:
    tets = part.derivation["elements"][TETS]
    inverse = pool.records(handle, TETS)[
        :, TET_INVERSE : TET_INVERSE + 9
    ].reshape(-1, 3, 3)
    columns = np.stack(
        [x[tets[:, k]] - x[tets[:, 0]] for k in (1, 2, 3)], axis=2
    )
    return np.linalg.det(columns @ inverse)


def _kinds(part) -> list[str]:
    return [k for k in SOLVE_KINDS if part.derivation["elements"][k].shape[0]]


def test_the_coloring_is_proper_and_lists_every_corner():
    parts = _mixed_scene()
    present = set()
    for part in parts:
        d = part.derivation
        colors = np.asarray(d["colors"])
        for kind in _kinds(part):
            present.add(kind)
            vertices = d["elements"][kind]
            ordered = np.sort(colors[vertices], axis=1)
            assert np.all(ordered[:, 1:] != ordered[:, :-1]), kind
        # A hinge joins 4 vertices and a tet 4, so a greedy coloring of these meshes stays within the tier's 8.
        assert len(d["color_offsets"]) - 1 <= 8
    assert present == set(SOLVE_KINDS)
    # Interior edges of a 6 x 4 grid: the grid's edges and one diagonal per cell, less the border's edges.
    nx, ny = 6, 4
    assert parts[2].derivation["elements"][HINGES].shape[0] == nx * (
        ny + 1
    ) + ny * (nx + 1) + nx * ny - 2 * (nx + ny)


def test_a_physical_material_weighs_its_sections_and_a_mass_replaces_its_total():
    """A sheet weighs `density thickness` per area, a cable `density pi radius^2` per length and a block `density`
    per volume; a spawn's mass scales every particle's alike to its total."""
    density = 800.0
    material = DeformableMaterial(
        density, 1e6, thickness=0.002, radius=0.01, rod_bending=1e-3
    )
    sheet = cloth(*grid_cloth((0.4, 0.3), (4, 3)), material)
    cable = rod(
        np.stack([np.linspace(0.0, 0.5, 6), np.zeros(6), np.zeros(6)], 1),
        material,
    )
    block = solid(*grid_solid((0.2, 0.1, 0.1), (2, 1, 1)), material)
    heavy = cloth(*grid_cloth((0.4, 0.3), (4, 3)), material, mass=0.25)
    pool, handles = spawned([sheet, cable, block, heavy], gravity=NO_GRAVITY)
    totals = [masses(pool, h).sum() for h in handles]
    np.testing.assert_allclose(
        totals[:3],
        [
            density * 0.002 * 0.4 * 0.3,
            density * np.pi * 0.01**2 * 0.5,
            density * 0.2 * 0.1 * 0.1,
        ],
        rtol=1e-12,
    )
    np.testing.assert_allclose(totals[3], 0.25, rtol=1e-12)
    np.testing.assert_allclose(
        masses(pool, handles[3]) / masses(pool, handles[0]),
        0.25 / totals[0],
        rtol=1e-12,
    )


def test_element_gradients_match_finite_differences_of_their_energies():
    parts = _mixed_scene()
    pool, handles = spawned(parts, gravity=NO_GRAVITY)
    rng = np.random.default_rng(3)
    step = 1e-6
    for part, handle in zip(parts, handles, strict=True):
        x = part.rest + 0.01 * rng.normal(size=part.rest.shape)
        for kind in _kinds(part):
            elements = part.derivation["elements"][kind]
            _, gradients, _ = pool.element_terms(handle, kind, x)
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
                        pool.element_terms(handle, kind, plus)[0]
                        - pool.element_terms(handle, kind, minus)[0]
                    ) / (2 * step)
                    scale = np.abs(gradients[rows]).max(axis=(1, 2)) + 1e-12
                    np.testing.assert_allclose(
                        gradients[rows, corners, axis] / scale,
                        difference[rows] / scale,
                        atol=1e-6,
                        err_msg=kind,
                    )


def _gradient_jacobian(pool, handle, part, kind, x, step=1e-6):
    """Per element and corner, the finite-difference derivative of the corner's gradient by its own position. A
    color's vertices share no element, so they move together and each element sees one corner move."""
    d = part.derivation
    elements = d["elements"][kind]
    jacobian = np.zeros((*elements.shape, 3, 3))
    moving = np.zeros(elements.shape, dtype=bool)
    offsets = d["color_offsets"]
    for color in range(len(offsets) - 1):
        vertices = np.asarray(
            d["color_vertices"][offsets[color] : offsets[color + 1]]
        )
        moved = np.isin(elements, vertices)
        moving |= moved
        for axis in range(3):
            plus = x.copy()
            minus = x.copy()
            plus[vertices, axis] += step
            minus[vertices, axis] -= step
            difference = (
                pool.element_terms(handle, kind, plus)[1]
                - pool.element_terms(handle, kind, minus)[1]
            ) / (2 * step)
            jacobian[..., axis] = np.where(
                moved[..., None], difference, jacobian[..., axis]
            )
    assert moving.all()
    return jacobian


def test_hessian_blocks_are_psd_and_exact_where_the_energy_is_convex():
    parts = _mixed_scene()
    pool, handles = spawned(parts, gravity=NO_GRAVITY)
    rng = np.random.default_rng(5)
    by_kind = {}
    for part, handle in zip(parts, handles, strict=True):
        rest = part.rest
        for kind in _kinds(part):
            by_kind.setdefault(kind, (part, handle))
            _, _, blocks = pool.element_terms(
                handle, kind, rest + 0.02 * rng.normal(size=rest.shape)
            )
            eigenvalues = np.linalg.eigvalsh(blocks)
            assert np.all(eigenvalues >= -1e-9 * np.abs(eigenvalues).max()), (
                kind
            )
            np.testing.assert_allclose(
                blocks,
                blocks.swapaxes(-1, -2),
                atol=1e-12 * np.abs(blocks).max(),
            )

    def exact(kind, x):
        part, handle = by_kind[kind]
        x = x(part.rest)
        _, _, blocks = pool.element_terms(handle, kind, x)
        expected = _gradient_jacobian(pool, handle, part, kind, x)
        np.testing.assert_allclose(
            blocks, expected, atol=1e-6 * np.abs(expected).max(), err_msg=kind
        )

    # Tet blocks are exact at any deformation, inverted included.
    exact(TETS, lambda rest: rest + 0.03 * rng.normal(size=rest.shape))
    # Stretched, the membrane's and the springs' exact blocks are PSD, so the projection keeps them.
    for kind in (TRIANGLES, SPRINGS):
        exact(kind, lambda rest: rest * 1.1)
    # At the rest angle the hinge's Gauss-Newton block is its exact block.
    exact(HINGES, lambda rest: rest)


def test_a_straight_rods_bend_block_is_exact_at_rest():
    part = rod(
        np.stack([np.linspace(0.0, 0.3, 7), np.zeros(7), np.zeros(7)], axis=1)
    )
    pool, (handle,) = spawned(part, gravity=NO_GRAVITY)
    _, _, blocks = pool.element_terms(handle, RODS, part.rest)
    expected = _gradient_jacobian(pool, handle, part, RODS, part.rest)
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
    part = rod(
        cable,
        DeformableMaterial.rod(density=density, stretch=1e4, bending=bending),
        pinned=[0, 1],
        drag=5.0,
    )
    pool, (handle,) = spawned(
        part, options=VbdOptions(substeps=10, iterations=20)
    )
    for _ in range(120):
        pool.step(1.0 / 60.0)
    beam = density * GRAVITY * length**4 / (8.0 * bending)
    np.testing.assert_allclose(
        1.0 - pool.positions(handle)[-1, 2],
        beam * (1.0 + 2.0 * segment / length),
        rtol=0.01,
    )


@pytest.mark.parametrize(
    ("real", "tolerance"), [(vd.f64, 1e-12), (vd.f32, 1e-5)]
)
def test_a_rest_shape_stays_at_rest(real, tolerance):
    parts = _mixed_scene()
    pool, handles = spawned(
        parts,
        real=real,
        options=VbdOptions(substeps=4, iterations=5),
        gravity=NO_GRAVITY,
    )
    for _ in range(10):
        pool.step(1.0 / 60.0)
    for part, handle in zip(parts, handles, strict=True):
        np.testing.assert_allclose(
            pool.positions(handle), part.rest, atol=tolerance
        )
        np.testing.assert_allclose(
            pool.velocities(handle), 0.0, atol=tolerance * 60.0 * 4.0
        )


def test_the_incremental_potential_decreases_every_iteration():
    """A sheet pinned at one edge with its other vertices scattered by 20% of an edge, compressing much of it, and
    released under gravity: each sweep lowers the substep's incremental potential."""
    positions, triangles = grid_cloth((0.4, 0.4), (8, 8))
    part = cloth(
        positions,
        triangles,
        DeformableMaterial.cloth(bending=1e-4),
        pinned=np.arange(9),
    )
    pool, (handle,) = spawned(
        part, options=VbdOptions(substeps=1, iterations=1)
    )
    rng = np.random.default_rng(7)
    start = part.rest.copy()
    start[9:] += 0.01 * rng.normal(size=start[9:].shape)
    pool.set_positions(handle, start)
    pool.predict(1.0 / 60.0)
    potentials = [pool.potential(handle)]
    for _ in range(30):
        pool.sweep()
        potentials.append(pool.potential(handle))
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
    # Its swing about the pinned edge strains nothing, so air drag rather than element damping stills it.
    part = cloth(
        positions,
        triangles,
        DeformableMaterial.cloth(
            density=0.2, stretch=2e3, bending=1e-5, damping=2e-3
        ),
        pinned=corners,
        drag=3.0,
    )
    pool, (handle,) = spawned(
        part, real=real, options=VbdOptions(substeps=10, iterations=10)
    )
    speeds = []
    for _ in range(240):
        pool.step(1.0 / 60.0)
        speeds.append(np.abs(pool.velocities(handle)).max())
    return part, pool, handle, corners, np.array(speeds)


@pytest.mark.parametrize("real", [vd.f64, vd.f32])
def test_a_cloth_pinned_at_two_corners_drapes_and_settles(real):
    part, pool, handle, corners, speeds = _drape(real)
    x = pool.positions(handle)
    assert np.all(np.isfinite(x))
    np.testing.assert_allclose(x[corners], part.rest[corners], atol=1e-6)
    # It hangs from the pinned edge: the far corners fall close to the sheet's length below it.
    assert x[[0, 10], 2].max() < 1.0 - 0.4
    assert speeds[-1] < 0.02
    assert speeds[-60:].max() < 0.05
    # The membrane holds its length: no edge stretches past 3%.
    triangles = part.derivation["elements"][TRIANGLES]
    edges = np.concatenate(
        [triangles[:, [0, 1]], triangles[:, [1, 2]], triangles[:, [2, 0]]]
    )
    rest = np.linalg.norm(np.diff(part.rest[edges], axis=1)[:, 0], axis=1)
    now = np.linalg.norm(np.diff(x[edges], axis=1)[:, 0], axis=1)
    assert np.max(now / rest) < 1.03


def test_a_free_cloth_falls_onto_the_ground_and_rests_on_it():
    positions, triangles = grid_cloth(
        (0.4, 0.4), (8, 8), origin=(0.0, 0.0, 0.2)
    )
    part = cloth(positions, triangles, DeformableMaterial.cloth(damping=2e-3))
    options = VbdOptions(substeps=10, iterations=10, contact_radius=0.005)
    pool, (handle,) = spawned(part, options=options, ground=Plane())
    lowest = []
    for _ in range(90):
        pool.step(1.0 / 60.0)
        lowest.append(pool.positions(handle)[:, 2].min())
    x = pool.positions(handle)
    # Never through the ground, and at rest within the contact radius, where the offset energy carries it.
    assert min(lowest) > 0.0
    assert x[:, 2].max() < options.contact_radius
    np.testing.assert_allclose(x[:, 2], options.contact_radius, atol=1e-3)
    np.testing.assert_allclose(x[:, :2], part.rest[:, :2], atol=1e-3)
    assert np.abs(pool.velocities(handle)).max() < 1e-2


def test_a_soft_cube_falls_bounces_and_settles_without_inverting():
    cube, tets = grid_solid(
        (0.2, 0.2, 0.2), (3, 3, 3), origin=(-0.1, -0.1, 0.4)
    )
    part = solid(
        cube,
        tets,
        DeformableMaterial.solid(
            density=500.0, young=2e4, poisson=0.3, damping=1e-3
        ),
    )
    options = VbdOptions(substeps=10, iterations=10, contact_stiffness=1e5)
    pool, (handle,) = spawned(part, options=options, ground=Plane())
    mass = masses(pool, handle)
    heights = []
    rises = []
    smallest = np.inf
    for _ in range(180):
        pool.step(1.0 / 60.0)
        x = pool.positions(handle)
        v = pool.velocities(handle)
        heights.append(np.sum(mass * x[:, 2]) / mass.sum())
        rises.append(np.sum(mass * v[:, 2]) / mass.sum())
        smallest = min(smallest, _tet_jacobians(pool, handle, part, x).min())
    assert smallest > 0.0
    touched = int(np.argmax(np.array(heights) < 0.1 + 0.05))
    # After it reaches the ground it moves back up: it bounces.
    assert max(rises[touched:]) > 0.05
    x = pool.positions(handle)
    assert x[:, 2].min() > 0.0
    assert np.abs(pool.velocities(handle)).max() < 2e-2
    # It rests on its bottom face, sagging under its weight.
    assert 0.08 < heights[-1] < 0.1 + options.contact_radius
    assert _tet_jacobians(pool, handle, part, x).min() > 0.5

"""Offset Geometric Contact of deformable surfaces with themselves and each other (self_contact.py)."""

from __future__ import annotations

import numpy as np
import vernon_dsl as vd
from engine.physics.deformable_contact import CONTACT_KIND, surface_primitives
from engine.physics.deformable_cook import (
    TRIANGLES,
    ClothMaterial,
    DeformableBuilder,
    SolidMaterial,
    grid_cloth,
    grid_solid,
)
from engine.physics.self_contact import SELF_FACE, cook_surface
from engine.physics.vbd import DeformableWorld, VbdOptions

H = 1.0 / 600.0
DT = 1.0 / 60.0


def _crossing_pairs(
    faces: np.ndarray, edges: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Every edge and face sharing no vertex, as index arrays."""
    e, f = np.meshgrid(
        np.arange(edges.shape[0]), np.arange(faces.shape[0]), indexing="ij"
    )
    e, f = e.ravel(), f.ravel()
    shared = np.any(edges[e][:, :, None] == faces[f][:, None, :], axis=(1, 2))
    return e[~shared], f[~shared]


def _crossings(
    x: np.ndarray, faces: np.ndarray, edges: np.ndarray, pairs
) -> int:
    """How many edges pass through a face they share no vertex with (Moller-Trumbore on the segments)."""
    e, f = pairs
    p = x[edges[e, 0]]
    d = x[edges[e, 1]] - p
    a, b, c = (x[faces[f, k]] for k in range(3))
    e1, e2 = b - a, c - a
    q = np.cross(d, e2)
    det = np.einsum("ij,ij->i", e1, q)
    ok = np.abs(det) > 1e-14
    inv = np.divide(1.0, det, out=np.zeros_like(det), where=ok)
    t0 = p - a
    u = np.einsum("ij,ij->i", t0, q) * inv
    r = np.cross(t0, e1)
    v = np.einsum("ij,ij->i", d, r) * inv
    t = np.einsum("ij,ij->i", e2, r) * inv
    return int(
        np.count_nonzero(
            ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t >= 0) & (t <= 1)
        )
    )


def _world(builder: DeformableBuilder, options: VbdOptions) -> DeformableWorld:
    world = DeformableWorld(builder.build(), vd.f64, options)
    world.surface_cook.validate(world.cooked.positions)
    return world


def _run(world: DeformableWorld, steps: int) -> int:
    """Steps `world`, returning the most crossings any step's end had."""
    surface = world.surface_cook
    pairs = _crossing_pairs(surface.faces, surface.edges)
    most = 0
    for _ in range(steps):
        world.step(DT)
        most = max(
            most,
            _crossings(world.positions, surface.faces, surface.edges, pairs),
        )
    assert np.all(np.isfinite(world.positions))
    return most


def _two_sheets(gap: float, cells: int = 3, material=None) -> DeformableBuilder:
    """Two parallel sheets, the upper `gap` above the lower and shifted a third of a cell."""
    builder = DeformableBuilder()
    size = 0.1
    shift = size / cells / 3.0
    for origin in ((-0.05, -0.05, 0.0), (-0.05 + shift, -0.05 + shift, gap)):
        positions, triangles = grid_cloth((size, size), (cells, cells), origin)
        builder.add_cloth(
            positions, triangles, material or ClothMaterial(damping=1e-3)
        )
    return builder


def test_surface_cooking_lists_every_primitive_once():
    builder = DeformableBuilder()
    positions, triangles = grid_cloth((0.3, 0.3), (5, 4), (0.0, 0.0, 0.3))
    builder.add_cloth(positions, triangles, ClothMaterial())
    cube, tets = grid_solid((0.1, 0.1, 0.1), (2, 3, 2), origin=(0.5, 0.0, 0.0))
    builder.add_solid(cube, tets, SolidMaterial())
    cooked = builder.build()
    faces, edges = surface_primitives(cooked)
    surface = cook_surface(
        cooked.positions, faces, edges, cooked.elements[TRIANGLES].shape[0]
    )
    surface.validate(cooked.positions)
    assert faces.shape[0] == 40 + 2 * (2 * 3 + 3 * 2 + 2 * 2) * 2


def test_self_contact_gradients_match_finite_differences_of_their_energies():
    """Each vertex row's gradient is by its vertex of its pairs' whole energies; the row holds half of each."""
    radius = 0.01
    options = VbdOptions(
        gravity=(0.0, 0.0, 0.0),
        ground=None,
        contact_radius=radius,
        contact_stiffness=1e3,
        self_contact=True,
    )
    world = _world(_two_sheets(0.004), options)
    rng = np.random.default_rng(21)
    points = world.cooked.positions + 5e-4 * rng.normal(
        size=world.cooked.positions.shape
    )
    world.positions = points
    world.predict(H)
    world.detect()
    records, counts, _ = world.contact_list()
    n = world.cooked.particles
    listed = np.nonzero(counts[:n])[0]
    assert listed.size > 16
    assert np.all(records[listed, 0, CONTACT_KIND] >= SELF_FACE)
    energies, gradients = world.contact_terms(points)
    # A pair is listed out to the radius's reach and has energy within the radius.
    listed = listed[energies[listed] > 0.0]
    assert listed.size > 16
    step = 1e-7
    difference = np.zeros((listed.size, 3))
    for k, v in enumerate(listed):
        for axis in range(3):
            plus = points.copy()
            plus[v, axis] += step
            minus = points.copy()
            minus[v, axis] -= step
            change = (
                world.contact_terms(plus)[0][v]
                - world.contact_terms(minus)[0][v]
            )
            difference[k, axis] = 2.0 * change / (2 * step)
    np.testing.assert_allclose(
        gradients[listed],
        difference,
        rtol=1e-5,
        atol=1e-6 * np.abs(gradients).max(),
    )


def test_the_incremental_potential_decreases_every_iteration_in_self_contact():
    """Two scattered sheets within the contact radius of each other, without friction: each bounded, backtracked
    sweep lowers the substep's potential, both sides of every pair moving. The coloring separates element
    neighbors only, so both sides of a self pair may move in one color, each against the other's start; their
    joint move can raise the potential by the order of their cross term once the sweeps have converged."""
    options = VbdOptions(
        substeps=1,
        iterations=1,
        gravity=(0.0, 0.0, 0.0),
        ground=None,
        friction=0.0,
        contact_radius=0.01,
        self_contact=True,
    )
    world = _world(_two_sheets(0.007, 6, ClothMaterial(bending=1e-4)), options)
    rng = np.random.default_rng(22)
    world.positions = world.cooked.positions + 0.002 * rng.normal(
        size=world.cooked.positions.shape
    )
    world.predict(H * 10)
    world.detect()
    assert world.contact_list()[1].sum() > 40
    potentials = [world.potential()]
    for _ in range(30):
        world.sweep()
        potentials.append(world.potential())
    potentials = np.array(potentials)
    assert np.all(np.diff(potentials) <= 1e-9 * np.abs(potentials).max()), (
        potentials
    )
    assert np.all(np.diff(potentials[:4]) < 0.0), potentials
    assert potentials[-1] < potentials[0]


def test_a_cloth_falls_onto_another_and_rests_on_it():
    builder = DeformableBuilder()
    for z, shift in ((0.02, 0.0), (0.08, 0.013)):
        positions, triangles = grid_cloth(
            (0.3, 0.3), (8, 8), (-0.15 + shift, -0.15 + shift, z)
        )
        builder.add_cloth(positions, triangles, ClothMaterial(damping=2e-3))
    options = VbdOptions(
        substeps=10, iterations=10, drag=1.0, self_contact=True
    )
    world = _world(builder, options)
    assert _run(world, 60) == 0
    x = world.positions
    lower, upper = x[:81], x[81:]
    assert lower[:, 2].max() < 2.0 * options.contact_radius
    # Over the lower sheet the upper lies a contact radius or so above it, not on the ground.
    over = (np.abs(upper[:, 0]) < 0.12) & (np.abs(upper[:, 1]) < 0.12)
    assert upper[over, 2].min() > lower[:, 2].max()
    assert (
        upper[over, 2].max() < lower[:, 2].min() + 3.0 * options.contact_radius
    )


def test_a_folded_cloth_does_not_cross_itself():
    """A strip on the ground with its far half lifted past upright over its near half: the far half falls onto the
    near one, and no edge passes through a face on the way."""
    rest, triangles = grid_cloth((0.4, 0.2), (16, 8), (0.0, 0.0, 0.0))
    crease = 0.2
    angle = np.radians(130.0)
    folded = rest.copy()
    far = rest[:, 0] > crease
    along = rest[far, 0] - crease
    folded[far, 0] = crease + np.cos(angle) * along
    folded[far, 2] = np.sin(angle) * along
    folded[:, 2] += 0.005
    builder = DeformableBuilder()
    builder.add_cloth(
        folded,
        triangles,
        ClothMaterial(damping=2e-3),
        rest=rest + [0.0, 0.0, 0.005],
    )
    options = VbdOptions(
        substeps=10, iterations=10, drag=1.0, self_contact=True
    )
    world = _world(builder, options)
    assert _run(world, 90) == 0
    x = world.positions
    tip = far & (rest[:, 0] > 0.39)
    # The far half's free edge has come down over the near half, above it.
    assert np.all(x[tip, 0] < crease)
    assert np.all(x[tip, 2] > x[~far, 2].max() - 1e-3)
    assert np.all(x[tip, 2] < 4.0 * options.contact_radius)


def test_a_soft_cube_rests_on_a_soft_cube():
    builder = DeformableBuilder()
    for z in (0.0, 0.12):
        cube, tets = grid_solid(
            (0.1, 0.1, 0.1), (2, 2, 2), origin=(0.0, 0.0, 0.003 + z)
        )
        builder.add_solid(cube, tets, SolidMaterial(young=2e4, damping=1e-3))
    options = VbdOptions(
        substeps=10, iterations=10, drag=1.0, self_contact=True
    )
    world = _world(builder, options)
    assert _run(world, 60) == 0
    x = world.positions
    lower, upper = x[:27], x[27:]
    assert upper[:, 2].min() > lower[:, 2].max()
    assert upper[:, 2].min() < lower[:, 2].max() + 3.0 * options.contact_radius

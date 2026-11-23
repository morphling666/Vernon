"""Offset Geometric Contact of a deformable's surface with itself (self_contact.py), its parts disjoint or not."""

from __future__ import annotations

import numpy as np
from deformable_harness import (
    NO_GRAVITY,
    cloth,
    grid_cloth,
    grid_solid,
    joined,
    solid,
    spawned,
)
from engine.physics.deformable_contact import CONTACT_KIND
from engine.physics.deformable_pool import DeformableMaterial
from engine.physics.ground import Plane
from engine.physics.self_contact import SELF_FACE
from engine.physics.vbd import VbdOptions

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


def _surface(part) -> tuple[np.ndarray, np.ndarray]:
    surface = part.derivation["surface"]
    return surface["faces"], surface["edges"]


def _run(pool, handle, part, steps: int) -> int:
    """Steps the pool, returning the most crossings any step's end had."""
    faces, edges = _surface(part)
    pairs = _crossing_pairs(faces, edges)
    most = 0
    for _ in range(steps):
        pool.step(DT)
        most = max(
            most, _crossings(pool.positions(handle), faces, edges, pairs)
        )
    assert np.all(np.isfinite(pool.positions(handle)))
    return most


def _two_sheets(gap: float, cells: int = 3, material=None, **kw):
    """Two parallel sheets as one cloth, the upper `gap` above the lower and shifted a third of a cell."""
    size = 0.1
    shift = size / cells / 3.0
    sheets = [
        grid_cloth((size, size), (cells, cells), origin)
        for origin in ((-0.05, -0.05, 0.0), (-0.05 + shift, -0.05 + shift, gap))
    ]
    return cloth(
        *joined(*sheets),
        material or DeformableMaterial.cloth(damping=1e-3),
        self_contact=True,
        **kw,
    )


def test_surface_derivation_lists_every_primitive_once():
    positions, triangles = grid_cloth((0.3, 0.3), (5, 4), (0.0, 0.0, 0.3))
    cube, tets = grid_solid((0.1, 0.1, 0.1), (2, 3, 2), origin=(0.5, 0.0, 0.0))
    for part, count in (
        (cloth(positions, triangles), 40),
        (solid(cube, tets), 2 * (2 * 3 + 3 * 2 + 2 * 2) * 2),
    ):
        faces, edges = _surface(part)
        assert faces.shape[0] == count
        assert np.unique(np.sort(faces, axis=1), axis=0).shape[0] == count
        sides = np.sort(
            np.concatenate(
                [faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]]
            ),
            axis=1,
        )
        np.testing.assert_array_equal(
            np.unique(np.sort(edges, axis=1), axis=0), np.unique(sides, axis=0)
        )
        assert part.derivation["surface"]["self_contact"] is not None


def test_self_contact_gradients_match_finite_differences_of_their_energies():
    """Each vertex row's gradient is by its vertex of its pairs' whole energies; the row holds half of each."""
    radius = 0.01
    options = VbdOptions(contact_radius=radius, contact_stiffness=1e3)
    part = _two_sheets(0.004)
    pool, (handle,) = spawned(part, options=options, gravity=NO_GRAVITY)
    rng = np.random.default_rng(21)
    points = part.rest + 5e-4 * rng.normal(size=part.rest.shape)
    pool.set_positions(handle, points)
    pool.predict(H)
    pool.detect()
    records, counts, _ = pool.contact_list(handle)
    n = handle.count
    listed = np.nonzero(counts[:n])[0]
    assert listed.size > 16
    assert np.all(records[listed, 0, CONTACT_KIND] >= SELF_FACE)
    energies, gradients = pool.contact_terms(handle, points)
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
                pool.contact_terms(handle, plus)[0][v]
                - pool.contact_terms(handle, minus)[0][v]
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
        substeps=1, iterations=1, friction=0.0, contact_radius=0.01
    )
    part = _two_sheets(0.007, 6, DeformableMaterial.cloth(bending=1e-4))
    pool, (handle,) = spawned(part, options=options, gravity=NO_GRAVITY)
    rng = np.random.default_rng(22)
    pool.set_positions(
        handle, part.rest + 0.002 * rng.normal(size=part.rest.shape)
    )
    pool.predict(H * 10)
    pool.detect()
    assert pool.contact_list(handle)[1].sum() > 40
    potentials = [pool.potential(handle)]
    for _ in range(30):
        pool.sweep()
        potentials.append(pool.potential(handle))
    potentials = np.array(potentials)
    assert np.all(np.diff(potentials) <= 1e-9 * np.abs(potentials).max()), (
        potentials
    )
    assert np.all(np.diff(potentials[:4]) < 0.0), potentials
    assert potentials[-1] < potentials[0]


def test_a_cloth_falls_onto_another_and_rests_on_it():
    sheets = [
        grid_cloth((0.3, 0.3), (8, 8), (-0.15 + shift, -0.15 + shift, z))
        for z, shift in ((0.02, 0.0), (0.08, 0.013))
    ]
    part = cloth(
        *joined(*sheets),
        DeformableMaterial.cloth(damping=2e-3),
        drag=1.0,
        self_contact=True,
    )
    options = VbdOptions(substeps=10, iterations=10)
    pool, (handle,) = spawned(part, options=options, ground=Plane())
    assert _run(pool, handle, part, 60) == 0
    x = pool.positions(handle)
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
    part = cloth(
        rest + [0.0, 0.0, 0.005],
        triangles,
        DeformableMaterial.cloth(damping=2e-3),
        drag=1.0,
        self_contact=True,
    )
    options = VbdOptions(substeps=10, iterations=10)
    pool, (handle,) = spawned(part, options=options, ground=Plane())
    pool.set_positions(handle, folded)
    assert _run(pool, handle, part, 90) == 0
    x = pool.positions(handle)
    tip = far & (rest[:, 0] > 0.39)
    # The far half's free edge has come down over the near half, above it.
    assert np.all(x[tip, 0] < crease)
    assert np.all(x[tip, 2] > x[~far, 2].max() - 1e-3)
    assert np.all(x[tip, 2] < 4.0 * options.contact_radius)


def _run_together(pool, handles, parts, steps: int) -> int:
    """Steps the pool, returning the most crossings any step's end had among the parts' surfaces taken as one."""
    offsets = np.cumsum([0] + [handle.count for handle in handles])
    faces = np.concatenate([_surface(p)[0] + o for p, o in zip(parts, offsets)])
    edges = np.concatenate([_surface(p)[1] + o for p, o in zip(parts, offsets)])
    pairs = _crossing_pairs(faces, edges)
    most = 0
    for _ in range(steps):
        pool.step(DT)
        x = np.concatenate([pool.positions(handle) for handle in handles])
        assert np.all(np.isfinite(x))
        most = max(most, _crossings(x, faces, edges, pairs))
    return most


def test_two_cloths_fall_one_onto_the_other_and_rest_on_it():
    """`test_a_cloth_falls_onto_another_and_rests_on_it` with the sheets two deformables of one world: each
    self-colliding deformable pairs with the others' surfaces too."""
    parts = [
        cloth(
            *grid_cloth((0.3, 0.3), (8, 8), (-0.15 + shift, -0.15 + shift, z)),
            DeformableMaterial.cloth(damping=2e-3),
            drag=1.0,
            self_contact=True,
        )
        for z, shift in ((0.02, 0.0), (0.08, 0.013))
    ]
    options = VbdOptions(substeps=10, iterations=10)
    pool, handles = spawned(parts, options=options, ground=Plane())
    assert _run_together(pool, handles, parts, 60) == 0
    lower, upper = (pool.positions(handle) for handle in handles)
    assert lower[:, 2].max() < 2.0 * options.contact_radius
    over = (np.abs(upper[:, 0]) < 0.12) & (np.abs(upper[:, 1]) < 0.12)
    assert upper[over, 2].min() > lower[:, 2].max()
    assert (
        upper[over, 2].max() < lower[:, 2].min() + 3.0 * options.contact_radius
    )


def test_a_soft_cube_rests_on_another_soft_cube():
    parts = [
        solid(
            *grid_solid(
                (0.1, 0.1, 0.1), (2, 2, 2), origin=(0.0, 0.0, 0.003 + z)
            ),
            DeformableMaterial.solid(young=2e4, damping=1e-3),
            drag=1.0,
            self_contact=True,
        )
        for z in (0.0, 0.12)
    ]
    options = VbdOptions(substeps=10, iterations=10)
    pool, handles = spawned(parts, options=options, ground=Plane())
    assert _run_together(pool, handles, parts, 60) == 0
    lower, upper = (pool.positions(handle) for handle in handles)
    assert upper[:, 2].min() > lower[:, 2].max()
    assert upper[:, 2].min() < lower[:, 2].max() + 3.0 * options.contact_radius


def test_a_cloth_without_self_contact_passes_through_another():
    """Only self-colliding deformables pair with each other's surfaces."""
    parts = [
        cloth(
            *grid_cloth((0.3, 0.3), (8, 8), (-0.15 + shift, -0.15 + shift, z)),
            DeformableMaterial.cloth(damping=2e-3),
            drag=1.0,
            self_contact=contact,
        )
        for z, shift, contact in ((0.02, 0.0, True), (0.08, 0.013, False))
    ]
    pool, handles = spawned(
        parts, options=VbdOptions(substeps=10, iterations=10), ground=Plane()
    )
    for _ in range(60):
        pool.step(DT)
    lower, upper = (pool.positions(handle) for handle in handles)
    over = (np.abs(upper[:, 0]) < 0.12) & (np.abs(upper[:, 1]) < 0.12)
    assert upper[over, 2].min() < lower[:, 2].max()


def test_a_soft_cube_rests_on_a_soft_cube():
    cubes = [
        grid_solid((0.1, 0.1, 0.1), (2, 2, 2), origin=(0.0, 0.0, 0.003 + z))
        for z in (0.0, 0.12)
    ]
    part = solid(
        *joined(*cubes),
        DeformableMaterial.solid(young=2e4, damping=1e-3),
        drag=1.0,
        self_contact=True,
    )
    options = VbdOptions(substeps=10, iterations=10)
    pool, (handle,) = spawned(part, options=options, ground=Plane())
    assert _run(pool, handle, part, 60) == 0
    x = pool.positions(handle)
    lower, upper = x[:27], x[27:]
    assert upper[:, 2].min() > lower[:, 2].max()
    assert upper[:, 2].min() < lower[:, 2].max() + 3.0 * options.contact_radius

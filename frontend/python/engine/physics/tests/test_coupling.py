"""Staggered coupling of deformables with the pools' bodies (coupling.py)."""

from __future__ import annotations

import numpy as np
import vernon_dsl as vd
from deformable_harness import cloth, grid_cloth
from engine.physics.bodies import Scene
from engine.physics.coupling import MeshDeformables, PoolCoupling
from engine.physics.deformable_contact import pose_row
from engine.physics.deformable_pool import DeformableMaterial
from engine.physics.template import (
    GRAVITY,
    JointType,
    ShapeKind,
    TemplateBuilder,
)
from engine.physics.vbd import VbdOptions

DT = 1.0 / 60.0


def _box_distance(points: np.ndarray, pose: np.ndarray, half) -> np.ndarray:
    """The signed distance from each point to a box of `half` extents at the body pose `pose` (w, x, y, z, origin)."""
    rotation = pose_row(pose[4:7], pose[0:4])[:9].reshape(3, 3)
    q = np.abs((points - pose[4:7]) @ rotation) - np.asarray(half)
    return np.linalg.norm(np.maximum(q, 0.0), axis=1) + np.minimum(
        q.max(axis=1), 0.0
    )


def _hammock(size: float, cells: int, material: DeformableMaterial):
    positions, triangles = grid_cloth(
        (size, size), (cells, cells), (-0.5 * size, -0.5 * size, 0.0)
    )
    edge = np.isclose(np.abs(positions[:, :2]), 0.5 * size).any(axis=1)
    return cloth(
        positions, triangles, material, pinned=np.flatnonzero(edge), drag=1.0
    )


def _box_inertia(mass, half):
    x, y, z = half
    return mass / 3.0 * np.array([y * y + z * z, x * x + z * z, x * x + y * y])


def _curtain(origin, size, cells, material: DeformableMaterial):
    """A sheet in the xz plane at `origin`, pinned along its top edge."""
    positions, triangles = grid_cloth(size, cells)
    positions = np.asarray(origin) + positions[:, [0, 2, 1]]
    top = np.isclose(positions[:, 2], origin[2] + size[1])
    return cloth(
        positions, triangles, material, pinned=np.flatnonzero(top), drag=1.0
    )


def test_a_box_dropped_on_a_hammock_comes_to_rest_on_it():
    """The cloth catches the box without a vertex entering it, and the box settles, the cloth pushing up on it by
    its weight on average, which a step-late response could not hold: the box would bounce higher each time."""
    half = (0.05, 0.05, 0.05)
    mass = 0.2
    hammock = _hammock(
        0.6, 16, DeformableMaterial.cloth(stretch=5e3, damping=2e-3)
    )
    scene = Scene(1, real=vd.f64, capacity=8, pair_capacity=8)
    body = scene.spawn_body(
        0, mass=mass, inertia=_box_inertia(mass, half), position=(0.0, 0.0, 0.1)
    )
    shape = scene.attach_shape(body, ShapeKind.BOX, half)
    options = VbdOptions(substeps=10, iterations=10)
    coupling = PoolCoupling(
        scene, [shape], MeshDeformables([hammock], options, ground=None)
    )
    pool, (handle,) = coupling.solver, coupling.handles
    nearest = np.inf
    heights, pushes = [], []
    for _ in range(200):
        coupling.step(DT)
        pose = (
            scene.bodies.storages["q"]
            .to_numpy()[scene.bodies.row(body)]
            .astype(np.float64)
        )
        nearest = min(
            nearest, _box_distance(pool.positions(handle), pose, half).min()
        )
        heights.append(pose[6])
        pushes.append(pool.collider_reactions(0)[0, 5] / DT)
    assert nearest > 0.0
    assert np.abs(pose[0:4] - [1.0, 0.0, 0.0, 0.0]).max() < 1e-3
    settled = np.array(heights[-50:])
    assert -0.2 < settled.min() and settled.max() < 0.05
    assert np.ptp(settled) < 3e-3
    np.testing.assert_allclose(np.mean(pushes[-50:]), mass * GRAVITY, rtol=0.02)


BAR_HALF = (0.3, 0.03, 0.05)
BAR_MASS = 2.0
HINGE = np.array([0.0, 0.0, 0.1])


def _arm():
    """A bar hinged at `HINGE` about z."""
    builder = TemplateBuilder()
    arm = builder.add_link(
        "arm",
        -1,
        JointType.REVOLUTE,
        mass=BAR_MASS,
        inertia=_box_inertia(BAR_MASS, BAR_HALF),
        center=(0.3, 0.0, 0.0),
        axis=(0.0, 0.0, 1.0),
        position=tuple(HINGE),
    )
    builder.add_shape(arm, ShapeKind.BOX, BAR_HALF, position=(0.3, 0.0, 0.0))
    return builder.build()


def _sweep():
    """The arm swinging at 2 rad/s through a curtain for 40 steps: per step the hinge's speed, the reactions'
    angular impulse about the hinge's axis, and the least distance from the cloth to the bar; and the cloth's mean y
    before and after."""
    curtain = _curtain(
        (0.15, 0.25, -0.05),
        (0.4, 0.3),
        (12, 9),
        DeformableMaterial.cloth(stretch=5e3, damping=2e-3),
    )
    options = VbdOptions(substeps=10, iterations=10)
    scene = Scene(
        1,
        real=vd.f64,
        capacity=16,
        pair_capacity=16,
        articulation_classes=((16, 1),),
    )
    articulation = scene.add_articulation(_arm(), 0, v=[2.0])
    (shape,) = scene.shapes.handles()
    coupling = PoolCoupling(
        scene, [shape], MeshDeformables([curtain], options, ground=None)
    )
    pool, (handle,) = coupling.solver, coupling.handles
    rows = []
    for _ in range(40):
        coupling.step(DT)
        frame = pool.poses(0)[0]
        rotation, origin = frame[0:9].reshape(3, 3), frame[9:12]
        local = np.abs((pool.positions(handle) - origin) @ rotation) - BAR_HALF
        distance = np.linalg.norm(np.maximum(local, 0.0), axis=1) + np.minimum(
            local.max(axis=1), 0.0
        )
        impulse = pool.collider_reactions(0)[0]
        rows.append(
            (
                scene.articulation_state(articulation)[1][0],
                impulse[2] + np.cross(origin - HINGE, impulse[3:6])[2],
                distance.min(),
            )
        )
    return (
        np.array(rows),
        curtain.rest[:, 1].mean(),
        pool.positions(handle)[:, 1].mean(),
    )


def test_a_hinged_arm_sweeping_through_a_curtain_loses_the_angular_momentum_the_cloth_takes():
    """An articulation's link pushes a curtain aside without a vertex entering it, and the link takes the
    reactions as its wrench over the next step: the hinge loses the angular impulse they have about its axis."""
    rows, start, end = _sweep()
    speeds, swings, distances = rows.T
    assert distances.min() > 0.0
    assert end > start + 0.02
    assert speeds[-1] < 1.9
    moment = _box_inertia(BAR_MASS, BAR_HALF)[2] + BAR_MASS * 0.3**2
    np.testing.assert_allclose(
        moment * (speeds[-1] - 2.0), swings[:-1].sum(), rtol=0.03
    )

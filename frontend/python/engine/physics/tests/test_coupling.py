"""Staggered coupling of deformables with the pools' bodies (coupling.py)."""

from __future__ import annotations

import numpy as np
import vernon_dsl as vd
from engine.physics.bodies import Scene
from engine.physics.coupling import MeshDeformables, ModelCoupling, PoolCoupling
from engine.physics.deformable_contact import pose_row
from engine.physics.deformable_cook import (
    ClothMaterial,
    DeformableBuilder,
    grid_cloth,
)
from engine.physics.model import Model, Step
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


def _hammock(size: float, cells: int, material: ClothMaterial):
    positions, triangles = grid_cloth(
        (size, size), (cells, cells), (-0.5 * size, -0.5 * size, 0.0)
    )
    edge = np.isclose(np.abs(positions[:, :2]), 0.5 * size).any(axis=1)
    builder = DeformableBuilder()
    builder.add_cloth(
        positions, triangles, material, pinned=np.flatnonzero(edge)
    )
    return builder.build()


def _box_inertia(mass, half):
    x, y, z = half
    return mass / 3.0 * np.array([y * y + z * z, x * x + z * z, x * x + y * y])


def _curtain(origin, size, cells, material: ClothMaterial):
    """A sheet in the xz plane at `origin`, pinned along its top edge."""
    positions, triangles = grid_cloth(size, cells)
    positions = np.asarray(origin) + positions[:, [0, 2, 1]]
    top = np.isclose(positions[:, 2], origin[2] + size[1])
    builder = DeformableBuilder()
    builder.add_cloth(
        positions, triangles, material, pinned=np.flatnonzero(top)
    )
    return builder.build()


def test_a_box_dropped_on_a_hammock_comes_to_rest_on_it():
    """The cloth catches the box without a vertex entering it, and the box settles, the cloth pushing up on it by
    its weight on average, which a step-late response could not hold: the box would bounce higher each time."""
    half = (0.05, 0.05, 0.05)
    mass = 0.2
    cooked = _hammock(0.6, 16, ClothMaterial(stretch=5e3, damping=2e-3))
    scene = Scene(1, real=vd.f64, capacity=8, pair_capacity=8)
    body = scene.spawn_body(
        0, mass=mass, inertia=_box_inertia(mass, half), position=(0.0, 0.0, 0.1)
    )
    shape = scene.attach_shape(body, ShapeKind.BOX, half)
    options = VbdOptions(substeps=10, iterations=10, ground=None, drag=1.0)
    coupling = PoolCoupling(scene, [shape], MeshDeformables(cooked, options))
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
            nearest, _box_distance(coupling.solver.positions, pose, half).min()
        )
        heights.append(pose[6])
        pushes.append(coupling.solver.reactions.to_numpy()[0, 5] / DT)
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


def _sweep(stack: str):
    """The arm swinging at 2 rad/s through a curtain for 40 steps, on the pools or a cooked model: per step the
    hinge's speed, the reactions' angular impulse about the hinge's axis, and the least distance from the cloth to
    the bar; and the cloth's mean y before and after."""
    cooked = _curtain(
        (0.15, 0.25, -0.05),
        (0.4, 0.3),
        (12, 9),
        ClothMaterial(stretch=5e3, damping=2e-3),
    )
    options = VbdOptions(substeps=10, iterations=10, ground=None, drag=1.0)
    if stack == "pools":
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
            scene, [shape], MeshDeformables(cooked, options)
        )

        def speed():
            return scene.articulation_state(articulation)[1][0]
    else:
        model = Model(_arm(), 1, real=vd.f64)
        model.state.v.copy_from_numpy(np.array([[2.0]]))
        coupling = ModelCoupling(
            model, Step(model.shape, 1), [0], MeshDeformables(cooked, options)
        )

        def speed():
            return model.state.v.to_numpy()[0, 0]

    rows = []
    for _ in range(40):
        coupling.step(DT)
        frame = coupling.solver.poses[0]
        rotation, origin = frame[0:9].reshape(3, 3), frame[9:12]
        local = (
            np.abs((coupling.solver.positions - origin) @ rotation) - BAR_HALF
        )
        distance = np.linalg.norm(np.maximum(local, 0.0), axis=1) + np.minimum(
            local.max(axis=1), 0.0
        )
        impulse = coupling.solver.reactions.to_numpy()[0].astype(np.float64)
        rows.append(
            (
                speed(),
                impulse[2] + np.cross(origin - HINGE, impulse[3:6])[2],
                distance.min(),
            )
        )
    return (
        np.array(rows),
        cooked.positions[:, 1].mean(),
        coupling.solver.positions[:, 1].mean(),
    )


def test_a_hinged_arm_sweeping_through_a_curtain_loses_the_angular_momentum_the_cloth_takes():
    """An articulation's link pushes a curtain aside without a vertex entering it, and the link takes the
    reactions as its wrench over the next step: the hinge loses the angular impulse they have about its axis. A
    cooked model's link does the same as the pools' link proxy."""
    pools, start, end = _sweep("pools")
    speeds, swings, distances = pools.T
    assert distances.min() > 0.0
    assert end > start + 0.02
    assert speeds[-1] < 1.9
    moment = _box_inertia(BAR_MASS, BAR_HALF)[2] + BAR_MASS * 0.3**2
    np.testing.assert_allclose(
        moment * (speeds[-1] - 2.0), swings[:-1].sum(), rtol=0.03
    )
    cooked, _, cooked_end = _sweep("cooked")
    np.testing.assert_allclose(cooked, pools, rtol=1e-6, atol=1e-9)
    np.testing.assert_allclose(cooked_end, end, atol=1e-9)

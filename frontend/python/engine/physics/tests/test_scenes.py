"""Phase 3's done criteria (architecture.md 13): cloth drapes on a moving robot without passing into it or through
itself, and a gripper squeezes a soft object and lifts it."""

from __future__ import annotations

import numpy as np
import vernon_dsl as vd
from deformable_harness import (
    NO_GRAVITY,
    cloth,
    grid_cloth,
    grid_solid,
    solid,
    spawned,
)
from engine.physics.bodies import Scene, SleepOptions
from engine.physics.coupling import MeshDeformables, PoolCoupling
from engine.physics.deformable_pool import DeformableMaterial
from engine.physics.islands import STAT_ITERATIONS, ContactStep
from engine.physics.template import (
    Actuator,
    JointDynamics,
    JointType,
    Material,
    Motor,
    MotorControl,
    ShapeKind,
    TemplateBuilder,
)
from engine.physics.vbd import VbdOptions
from test_self_contact import _crossing_pairs, _crossings

DT = 1.0 / 60.0
UPPER = (0.15, 0.03, 0.03)
FORE = (0.12, 0.025, 0.025)


def _box_inertia(mass, half):
    x, y, z = half
    return mass / 3.0 * np.array([y * y + z * z, x * x + z * z, x * x + y * y])


def _yaw_arm():
    """Two bars yawing about vertical joints under position control, the upper from 0.3 m above the ground."""
    # Motor forces are explicit: h kv must stay under twice a joint's effective inertia, which geared motors' armature
    # raises well past the bars' own.
    motor = Motor(control=MotorControl.POSITION, kp=50.0, kv=3.0)
    geared = JointDynamics(armature=0.05)
    builder = TemplateBuilder()
    upper = builder.add_link(
        "upper",
        -1,
        JointType.REVOLUTE,
        mass=1.0,
        inertia=_box_inertia(1.0, UPPER),
        center=(UPPER[0], 0.0, 0.0),
        position=(0.0, 0.0, 0.3),
        dynamics=geared,
        actuator=Actuator(motor),
    )
    builder.add_shape(
        upper, ShapeKind.BOX, UPPER, position=(UPPER[0], 0.0, 0.0)
    )
    fore = builder.add_link(
        "fore",
        upper,
        JointType.REVOLUTE,
        mass=0.5,
        inertia=_box_inertia(0.5, FORE),
        center=(FORE[0], 0.0, 0.0),
        position=(2.0 * UPPER[0], 0.0, 0.0),
        dynamics=geared,
        actuator=Actuator(motor),
    )
    builder.add_shape(fore, ShapeKind.BOX, FORE, position=(FORE[0], 0.0, 0.0))
    return builder.build()


def _command(scene: Scene, articulation, values) -> None:
    row = scene.articulations.row(articulation)
    command = np.zeros(
        scene.articulations.layout.sizes["dofs"], dtype=scene.dtype
    )
    command[: len(values)] = values
    scene.articulations.control.command[row] = command


def test_cloth_drapes_on_a_moving_robot_without_entering_it_or_itself():
    """A sheet falls over a two-link arm and hangs on its upper bar; then both joints swing through half a radian
    and more, carrying it. At no step's end is a vertex inside a bar or an edge through a face of the sheet."""
    scene = Scene(
        1,
        real=vd.f64,
        capacity=16,
        pair_capacity=16,
        articulation_classes=((16, 1),),
    )
    arm = scene.add_articulation(_yaw_arm(), 0)
    shapes = scene.shapes.handles()
    halves = (UPPER, FORE)
    positions, triangles = grid_cloth(
        (0.36, 0.36), (12, 12), (-0.03, -0.18, 0.36)
    )
    sheet = cloth(
        positions,
        triangles,
        DeformableMaterial.cloth(stretch=5e3, bending=1e-5, damping=2e-3),
        drag=1.0,
        self_contact=True,
    )
    options = VbdOptions(substeps=10, iterations=10)
    coupling = PoolCoupling(scene, shapes, MeshDeformables([sheet], options))
    pool, (handle,) = coupling.solver, coupling.handles
    surface = sheet.derivation["surface"]
    faces, edges = surface["faces"], surface["edges"]
    pairs = _crossing_pairs(faces, edges)
    nearest, crossings, swing = np.inf, 0, []
    for step in range(180):
        t = max(step * DT - 1.0, 0.0)
        target = np.array([0.6, 0.7]) * np.sin(np.pi * t)
        _command(scene, arm, target)
        coupling.step(DT)
        x = pool.positions(handle)
        for k, half in enumerate(halves):
            frame = pool.poses(0)[k]
            local = np.abs((x - frame[9:12]) @ frame[0:9].reshape(3, 3)) - half
            distance = np.linalg.norm(
                np.maximum(local, 0.0), axis=1
            ) + np.minimum(local.max(axis=1), 0.0)
            nearest = min(nearest, distance.min())
        crossings = max(crossings, _crossings(x, faces, edges, pairs))
        swing.append(scene.articulation_state(arm)[0][:2])
    assert np.all(np.isfinite(x))
    assert nearest > 0.0
    assert crossings == 0
    # The arm swung through its commanded peaks, and the sheet still hangs on the upper bar.
    swing = np.array(swing)
    np.testing.assert_allclose(swing.max(axis=0), [0.6, 0.7], atol=0.03)
    np.testing.assert_allclose(swing.min(axis=0), [-0.6, -0.7], atol=0.03)
    frame = pool.poses(0)[0]
    local = np.abs((x - frame[9:12]) @ frame[0:9].reshape(3, 3)) - UPPER
    touching = (
        np.linalg.norm(np.maximum(local, 0.0), axis=1)
        < 3.0 * options.contact_radius
    )
    assert np.count_nonzero(touching) >= 10


CUBE = 0.06
RADIUS = 0.004
FINGER = (0.01, 0.03, 0.03)


def _gripper(height: float, gap: float):
    """A carriage on a vertical slider with two fingers on horizontal sliders, all under position control; the
    fingers' inner faces start `gap` apart at `height`."""
    grip = Material(friction=1.0)
    builder = TemplateBuilder()
    lift = builder.add_link(
        "lift",
        -1,
        JointType.PRISMATIC,
        mass=0.5,
        inertia=(1e-3, 1e-3, 1e-3),
        position=(0.0, 0.0, height),
        actuator=Actuator(
            Motor(control=MotorControl.POSITION, kp=5000.0, kv=80.0)
        ),
    )
    finger = Motor(control=MotorControl.POSITION, kp=400.0, kv=20.0)
    for name, side in (("left", -1.0), ("right", 1.0)):
        link = builder.add_link(
            name,
            lift,
            JointType.PRISMATIC,
            mass=0.2,
            inertia=_box_inertia(0.2, FINGER),
            axis=(1.0, 0.0, 0.0),
            position=(side * (0.5 * gap + FINGER[0]), 0.0, 0.0),
            actuator=Actuator(finger),
        )
        builder.add_shape(link, ShapeKind.BOX, FINGER, material=grip)
    return builder.build()


def test_a_gripper_squeezes_a_soft_cube_and_lifts_it():
    """The fingers close past the promoted cube's sides and squeeze it, then the carriage rises 8 cm: friction from
    the squeeze carries the cube's weight, so it rises with the fingers, pressed narrower, none of its tets inverted."""
    positions, tets = grid_solid(
        (CUBE, CUBE, CUBE), (2, 2, 2), origin=(-0.5 * CUBE, -0.5 * CUBE, 0.0)
    )
    pool, (handle,) = spawned(
        solid(
            positions,
            tets,
            DeformableMaterial.solid(500.0, 5e4, 0.3, 0.005),
            position=(0.0, 0.0, RADIUS),
        ),
        gravity=NO_GRAVITY,
    )
    scene = Scene(
        1,
        real=vd.f64,
        capacity=64,
        pair_capacity=128,
        articulation_classes=((16, 1),),
    )
    scene.sleep = SleepOptions(time=0.0)
    scene.attach_plane(0)
    grip = scene.add_material(Material(friction=1.0))
    cube = scene.promote_solid(0, pool, handle, radius=RADIUS, material=grip)
    # The fingers span all three particle layers and clear the ground by 6 mm.
    height = 0.036
    reach = 0.5 * CUBE + RADIUS
    gripper = scene.add_articulation(_gripper(height, 2.0 * reach + 0.02), 0)
    scene.write_settings(DT, 4)
    step = ContactStep.for_scene(scene, 4)
    arguments = scene.step_arguments()
    rows = [scene.bodies.row(particle) for particle in cube.particles]

    def points():
        return (
            scene.bodies.storages["q"].to_numpy()[rows, 4:7].astype(np.float64)
        )

    # Each finger closes 1 cm to touch and 5 mm past, a squeeze of 2 N against its stiffness.
    close = 0.015
    for _ in range(60):
        _command(scene, gripper, [0.0, close, -close])
        step(*arguments)
    squeezed = points()
    assert np.ptp(squeezed[:, 0]) < CUBE - 2.5e-4
    start = squeezed[:, 2].mean()
    finger_start = scene.articulation_state(gripper)[0][0]
    for k in range(120):
        _command(
            scene, gripper, [0.08 * min((k + 1) / 60.0, 1.0), close, -close]
        )
        step(*arguments)
    x = points()
    rise = scene.articulation_state(gripper)[0][0] - finger_start
    assert rise > 0.07
    np.testing.assert_allclose(x[:, 2].mean() - start, rise, atol=5e-3)
    assert x[:, 2].min() > 0.06
    assert np.ptp(x[:, 0]) < CUBE - 2.5e-4
    corners = x[cube.tets]
    assert (
        np.linalg.det(
            np.stack([corners[:, k] - corners[:, 0] for k in (1, 2, 3)], axis=2)
        ).min()
        > 0.0
    )
    assert (
        scene.contact_stats.to_numpy()[STAT_ITERATIONS]
        < scene.solver.newton_iterations
    )
    scene.validate(device=True)

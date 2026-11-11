"""Articulations in a scene's islands against the cooked step: a robot on a pool plane follows the robot on the cooked
plane, a one-link articulation pushes a box as a free body does, and a hinged arm sweeps a box away."""

import numpy as np
import pytest
import vernon_dsl as vd
from engine.physics.bodies import Scene
from engine.physics.islands import STAT_ITERATIVE, STAT_UNMERGED, ContactStep
from engine.physics.template import JointType, ShapeKind, TemplateBuilder
from physics_harness import Runner


def _box_inertia(mass, half):
    x, y, z = half
    return mass / 3.0 * np.array([y * y + z * z, x * x + z * z, x * x + y * y])


def _robot():
    """A free box with a hinged box on its side, dropped onto the ground."""
    builder = TemplateBuilder()
    base_half = (0.1, 0.1, 0.05)
    leg_half = (0.05, 0.05, 0.05)
    base = builder.add_link(
        "base",
        -1,
        JointType.FREE,
        mass=1.0,
        inertia=_box_inertia(1.0, base_half),
        initial=(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.12),
    )
    builder.add_shape(base, ShapeKind.BOX, base_half)
    leg = builder.add_link(
        "leg",
        base,
        JointType.REVOLUTE,
        mass=0.5,
        inertia=_box_inertia(0.5, leg_half),
        axis=(0.0, 1.0, 0.0),
        position=(0.16, 0.0, -0.02),
    )
    builder.add_shape(leg, ShapeKind.BOX, leg_half)
    return builder.build()


class SceneRunner:
    def __init__(
        self,
        scene: Scene,
        articulation,
        dt: float,
        substeps: int = 1,
        **options,
    ) -> None:
        scene.write_settings(dt, substeps)
        self.scene = scene
        self.articulation = articulation
        self.step = ContactStep.for_scene(scene, substeps, **options)
        self.arguments = scene.step_arguments()

    @property
    def tree_q(self) -> np.ndarray:
        return self.scene.articulation_state(self.articulation)[0]

    @property
    def tree_v(self) -> np.ndarray:
        return self.scene.articulation_state(self.articulation)[1]

    @property
    def q(self) -> np.ndarray:
        return self.scene.bodies.storages["q"].to_numpy().astype(np.float64)

    @property
    def stats(self) -> np.ndarray:
        return self.scene.contact_stats.to_numpy()

    def run(self, steps: int, each=None) -> None:
        for index in range(steps):
            self.step(*self.arguments)
            if each is not None:
                each(index)


def _plane_scene(real, capacity=16, classes=((16, 1),)):
    scene = Scene(
        1,
        real=real,
        capacity=capacity,
        pair_capacity=16,
        articulation_classes=classes,
    )
    scene.attach_plane(0)
    return scene


@pytest.mark.parametrize(
    ("island_classes", "iterative"),
    [(None, False), (((6, 12, 18, 24, 30), ()), True)],
    ids=["workgroup class", "iterative class"],
)
def test_a_robot_on_a_pool_plane_follows_the_robot_on_the_cooked_plane(
    island_classes, iterative
):
    template = _robot()
    cooked = Runner(template, dt=0.01)
    scene = _plane_scene(vd.f64)
    options = (
        {} if island_classes is None else {"island_classes": island_classes}
    )
    pool = SceneRunner(
        scene, scene.add_articulation(template, 0), 0.01, **options
    )
    expected = []
    found = []
    iterative_steps = []
    cooked.run(
        80,
        each=lambda _: expected.append(
            np.concatenate([cooked.q[0], cooked.v[0]])
        ),
    )

    def record(_):
        found.append(np.concatenate([pool.tree_q, pool.tree_v]))
        iterative_steps.append(pool.stats[STAT_ITERATIVE])

    pool.run(80, each=record)
    assert pool.stats[STAT_UNMERGED] == 0
    assert (max(iterative_steps) > 0) == iterative
    expected, found = np.array(expected), np.array(found)
    np.testing.assert_allclose(found, expected, atol=1e-7)
    # It came to rest on the ground, on its base and its leg; q is the base's 7 then the hinge's angle.
    assert abs(found[-1, 6] - 0.05) < 2e-2
    assert np.abs(found[-1, 8:]).max() < 1e-2


def _pusher(articulated: bool, real=vd.f64):
    """A box sliding into a box at rest, as a one-link articulation or as a free body; per step the pusher's and the
    box's (q, v)."""
    half = (0.1, 0.1, 0.1)
    inertia = _box_inertia(1.0, half)
    q0 = (1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.1)
    v0 = (0.0, 0.0, 0.0, 1.5, 0.0, 0.0)
    scene = _plane_scene(real)
    box = scene.spawn_body(
        0, mass=1.0, inertia=inertia, position=(0.3, 0.0, 0.1)
    )
    scene.attach_shape(box, ShapeKind.BOX, half)
    articulation = None
    if articulated:
        builder = TemplateBuilder()
        link = builder.add_link(
            "pusher", -1, JointType.FREE, mass=1.0, inertia=inertia, initial=q0
        )
        builder.add_shape(link, ShapeKind.BOX, half)
        articulation = scene.add_articulation(builder.build(), 0, v=v0)
    else:
        pusher = scene.spawn_body(
            0,
            mass=1.0,
            inertia=inertia,
            position=q0[4:],
            spin=v0[:3],
            velocity=v0[3:],
        )
        scene.attach_shape(pusher, ShapeKind.BOX, half)
    runner = SceneRunner(scene, articulation, 0.01)
    box_row = scene.bodies.row(box)
    trajectory = []

    def record(_):
        v = scene.bodies.storages["v"].to_numpy().astype(np.float64)
        q = scene.bodies.storages["q"].to_numpy().astype(np.float64)
        if articulated:
            pusher_state = np.concatenate([runner.tree_q, runner.tree_v])
        else:
            pusher_row = 1 - box_row
            pusher_state = np.concatenate([q[pusher_row], v[pusher_row]])
        trajectory.append(
            np.concatenate([pusher_state, q[box_row], v[box_row]])
        )

    runner.run(60, each=record)
    assert runner.stats[STAT_UNMERGED] == 0
    scene.validate(device=True)
    return np.array(trajectory)


def test_a_one_link_articulation_pushes_a_box_as_a_free_body_does():
    expected = _pusher(False)
    found = _pusher(True)
    np.testing.assert_allclose(found, expected, atol=1e-7)
    # The box was pushed.
    assert found[-1, 13 + 4] > 0.32


def _arm(real):
    """A bar hinged at the world about z, swinging into a box on the ground; per step the hinge's angle and speed and
    the box's (q, v)."""
    builder = TemplateBuilder()
    bar_half = (0.3, 0.03, 0.05)
    arm = builder.add_link(
        "arm",
        -1,
        JointType.REVOLUTE,
        mass=2.0,
        inertia=_box_inertia(2.0, bar_half),
        center=(0.3, 0.0, 0.0),
        axis=(0.0, 0.0, 1.0),
        position=(0.0, 0.0, 0.1),
    )
    builder.add_shape(arm, ShapeKind.BOX, bar_half, position=(0.3, 0.0, 0.0))
    scene = _plane_scene(real)
    articulation = scene.add_articulation(builder.build(), 0, v=[2.0])
    half = (0.05, 0.05, 0.05)
    box = scene.spawn_body(
        0,
        mass=0.5,
        inertia=_box_inertia(0.5, half),
        position=(0.45, 0.15, 0.05),
    )
    scene.attach_shape(box, ShapeKind.BOX, half)
    runner = SceneRunner(scene, articulation, 0.01)
    row = scene.bodies.row(box)
    trajectory = []

    def record(_):
        q = scene.bodies.storages["q"].to_numpy().astype(np.float64)
        v = scene.bodies.storages["v"].to_numpy().astype(np.float64)
        trajectory.append(
            np.concatenate(
                [runner.tree_q[:1], runner.tree_v[:1], q[row], v[row]]
            )
        )

    runner.run(50, each=record)
    assert runner.stats[STAT_UNMERGED] == 0
    scene.validate(device=True)
    return np.array(trajectory)


@pytest.mark.parametrize("real", [vd.f64, vd.f32])
def test_a_hinged_arm_sweeps_a_box_away(real):
    trajectory = _arm(real)
    assert np.isfinite(trajectory).all()
    angle, speed = trajectory[:, 0], trajectory[:, 1]
    box_y = trajectory[:, 2 + 5]
    # The bar slowed when it struck the box and the box went off ahead of it, staying on the ground.
    assert speed[-1] < 1.9
    assert box_y[-1] > 0.25
    assert angle[-1] > 0.3
    assert np.abs(trajectory[:, 2 + 6] - 0.05).max() < 1e-2

"""Stress scenes for the rigid step: tall towers, pyramids, extreme mass ratios, a long free chain, stairs, fast
projectiles against thin walls and long resting runs. Each checks what a mature engine keeps: stacks stand without
drift, contacts hold at any mass ratio, nothing tunnels, and the step never gains energy."""

import numpy as np
import pytest
from engine.physics.bodies import Scene, SleepOptions
from engine.physics.islands import ContactStep
from engine.physics.template import (
    GRAVITY,
    JointType,
    ShapeKind,
    TemplateBuilder,
)
from physics_harness import Runner

HALF = 0.1


def _box_inertia(mass, half):
    x, y, z = half
    return mass / 3.0 * np.array([y * y + z * z, x * x + z * z, x * x + y * y])


class _Pools:
    def __init__(self, scene: Scene, dt: float = 0.01, substeps: int = 1):
        scene.write_settings(dt, substeps)
        self.scene = scene
        self.step = ContactStep.for_scene(scene, substeps)
        self.arguments = scene.step_arguments()

    def run(self, steps: int, each=None) -> None:
        for index in range(steps):
            self.step(*self.arguments)
            if self.scene.grow_pairs():
                raise AssertionError("a step overflowed the pair buffer")
            if each is not None:
                each(index)

    @property
    def q(self) -> np.ndarray:
        return self.scene.bodies.storages["q"].to_numpy().astype(np.float64)

    @property
    def v(self) -> np.ndarray:
        return self.scene.bodies.storages["v"].to_numpy().astype(np.float64)


def _box(scene, world, position, mass=1.0, half=HALF):
    body = scene.spawn_body(
        world,
        mass=mass,
        inertia=_box_inertia(mass, (half, half, half)),
        position=position,
    )
    scene.attach_shape(body, ShapeKind.BOX, (half, half, half))
    return body


def _assert_rest(pools, bodies, starts, tolerance, speed=1e-3):
    q = pools.q
    v = pools.v
    for body, start in zip(bodies, starts):
        row = pools.scene.bodies.row(body)
        np.testing.assert_allclose(q[row, 4:7], start, atol=tolerance)
        assert np.abs(v[row]).max() < speed


def test_a_twenty_box_tower_stands_awake_for_a_thousand_steps():
    scene = Scene(1, capacity=24, pair_capacity=96)
    scene.sleep = SleepOptions(time=0.0)
    scene.attach_plane(0)
    starts = [
        np.array([0.0, 0.0, HALF + 2.0 * HALF * level]) for level in range(20)
    ]
    bodies = [_box(scene, 0, start) for start in starts]
    pools = _Pools(scene)
    pools.run(500)
    settled = pools.q.copy()
    pools.run(500)
    q = pools.q
    rows = [scene.bodies.row(body) for body in bodies]
    # The near-rigid contacts sink under the load they carry (design.md "Physics on the world" gives the law); once
    # settled the tower neither creeps nor sways.
    np.testing.assert_allclose(q[rows, 4:7], settled[rows, 4:7], atol=1e-5)
    np.testing.assert_allclose(q[rows, 4:6], 0.0, atol=1e-4)
    sunk = np.array([start[2] for start in starts]) - q[rows, 6]
    # Level k rests on a contact carrying 20 - k boxes whose Delassus is one box's on the plane and two boxes' above.
    law = GRAVITY * 0.01 * 0.01 * (1.0 + 1.0 / np.pi) / (4.0 * np.pi * np.pi)
    loads = 20.0 - np.arange(20)
    contacts = loads * np.where(np.arange(20) == 0, 1.0, 2.0) * law
    np.testing.assert_allclose(sunk, np.cumsum(contacts), rtol=0.05)
    assert np.abs(pools.v[rows]).max() < 1e-4


def test_a_pyramid_of_fifteen_boxes_stands():
    scene = Scene(1, capacity=20, pair_capacity=96)
    scene.attach_plane(0)
    spacing = 2.0 * HALF + 2e-3
    starts = []
    for level, count in enumerate(range(5, 0, -1)):
        for i in range(count):
            x = (i - 0.5 * (count - 1)) * spacing
            starts.append(np.array([x, 0.0, HALF + 2.0 * HALF * level]))
    bodies = [_box(scene, 0, start) for start in starts]
    pools = _Pools(scene)
    pools.run(400)
    _assert_rest(pools, bodies, starts, 5e-3)


@pytest.mark.parametrize(
    "ratio", [1e3, 1e-3], ids=["heavy_on_light", "light_on_heavy"]
)
def test_boxes_rest_on_each_other_at_extreme_mass_ratios(ratio):
    dt = 0.01
    scene = Scene(1, capacity=4, pair_capacity=16)
    scene.sleep = SleepOptions(time=0.0)
    scene.attach_plane(0)
    starts = [np.array([0.0, 0.0, HALF]), np.array([0.0, 0.0, 3.0 * HALF])]
    bodies = [_box(scene, 0, starts[0]), _box(scene, 0, starts[1], mass=ratio)]
    pools = _Pools(scene, dt)
    # Each contact's compliance is tuned to its own Delassus diagonal, the light box's, so a heavy box above it rings
    # sqrt(ratio) times slower than a step and only damps out over seconds.
    pools.run(900)
    q = pools.q
    rows = [scene.bodies.row(body) for body in bodies]
    # A near-rigid contact carrying `load` sinks by `load h^2 (1 + 1/pi) W / (4 pi^2)`, `W` the Delassus of its
    # bodies' translation: the bottom box's alone on the plane, both boxes' between them.
    law = GRAVITY * dt * dt * (1.0 + 1.0 / np.pi) / (4.0 * np.pi * np.pi)
    bottom = law * (1.0 + ratio)
    between = law * ratio * (1.0 + 1.0 / ratio)
    np.testing.assert_allclose(
        starts[0][2] - q[rows[0], 6], bottom, rtol=0.1, atol=1e-5
    )
    np.testing.assert_allclose(
        starts[1][2] - q[rows[1], 6], bottom + between, rtol=0.1, atol=1e-5
    )
    np.testing.assert_allclose(q[rows, 4:6], 0.0, atol=1e-4)
    assert np.abs(pools.v[rows]).max() < 1e-3


def _chain(links: int, length: float, mass: float):
    """A chain of `links` rods along x hinged about y, its first link hinged to the world at 1 m."""
    builder = TemplateBuilder()
    inertia = (
        1e-6,
        mass * length * length / 12.0,
        mass * length * length / 12.0,
    )
    parent = -1
    for k in range(links):
        parent = builder.add_link(
            f"link{k}",
            parent,
            JointType.REVOLUTE,
            mass=mass,
            inertia=inertia,
            center=(0.5 * length, 0.0, 0.0),
            axis=(0.0, 1.0, 0.0),
            position=(0.0, 0.0, 1.0) if k == 0 else (length, 0.0, 0.0),
        )
    return builder.build()


def _quaternion_matrix(q):
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


CHAIN = (20, 0.1, 0.1)


def _mujoco_chain(dt: float) -> str:
    """`_chain(*CHAIN)` as MJCF, stepped by MuJoCo's semi-implicit Euler."""
    links, length, mass = CHAIN
    inertia = mass * length * length / 12.0
    body = ""
    for k in reversed(range(links)):
        position = "0 0 1" if k == 0 else f"{length} 0 0"
        body = (
            f'<body pos="{position}"><joint type="hinge" axis="0 1 0"/>'
            f'<inertial pos="{0.5 * length} 0 0" mass="{mass}" diaginertia="1e-6 {inertia} {inertia}"/>'
            f"{body}</body>"
        )
    return (
        f'<mujoco><option timestep="{dt}" integrator="Euler" gravity="0 0 {-GRAVITY}">'
        f'<flag contact="disable"/></option><worldbody>{body}</worldbody></mujoco>'
    )


def test_a_twenty_link_chain_follows_mujocos_euler_step():
    """With no contact the step is MuJoCo's semi-implicit Euler: `v' = v + h M(q)^-1 (tau - c(q, v))`, then
    `q' = q + h v'`. Both take the velocity product explicitly, which gains energy once the chain whips (both blow up
    at the same step at 5 ms), so the chain is compared while it falls."""
    mujoco = pytest.importorskip("mujoco")
    dt = 0.005
    runner = Runner(_chain(*CHAIN), dt=dt, ground=None)
    model = mujoco.MjModel.from_xml_string(_mujoco_chain(dt))
    data = mujoco.MjData(model)
    for _ in range(100):
        runner.run(1)
        mujoco.mj_step(model, data)
    np.testing.assert_allclose(runner.q[0], data.qpos, atol=1e-8)
    np.testing.assert_allclose(runner.v[0], data.qvel, atol=1e-6)


def test_a_twenty_link_chain_swings_at_a_millisecond_without_gaining_energy():
    links, length, mass = CHAIN
    template = _chain(links, length, mass)
    runner = Runner(template, dt=0.001, ground=None)
    center = np.array([0.5 * length, 0.0, 0.0])
    inertia = np.diag(
        (1e-6, mass * length * length / 12.0, mass * length * length / 12.0)
    )

    def energy() -> float:
        poses = runner.sensor("link_poses")[0]
        velocities = runner.sensor("link_velocities")[0]
        total = 0.0
        for k in range(links):
            rotation = _quaternion_matrix(poses[k, 3:7])
            arm = rotation @ center
            spin = velocities[k, 0:3]
            linear = velocities[k, 3:6] + np.cross(spin, arm)
            height = poses[k, 2] + arm[2]
            total += 0.5 * mass * linear @ linear
            total += 0.5 * spin @ (rotation @ inertia @ rotation.T) @ spin
            total += mass * GRAVITY * height
        return total

    runner.run(1)
    energies = [energy()]

    def record(_):
        energies.append(energy())

    runner.run(500, record)
    energies = np.array(energies)
    assert np.all(np.isfinite(energies))
    # Over its first swing down the explicit velocity product gains under 1% of the energy it falls by.
    scale = links * mass * GRAVITY * links * length
    assert np.abs(energies - energies[0]).max() < 1e-2 * scale
    tip = runner.sensor("link_poses")[0, links - 1, 2]
    assert tip < 0.9


STEP_RUN = 0.3
STEP_RISE = 0.1
STEPS = 5


def _stairs(scene):
    """`STEPS` steps descending along +x from a top of `STEPS * STEP_RISE`, on the plane."""
    tops = []
    for k in range(STEPS):
        top = STEP_RISE * (STEPS - k)
        scene.attach_shape(
            None,
            ShapeKind.BOX,
            (0.5 * STEP_RUN, 0.5, 0.5 * top),
            world=0,
            position=(STEP_RUN * (k + 0.5), 0.0, 0.5 * top),
        )
        tops.append(top)
    return tops


def test_a_ball_rolls_down_stairs_without_sinking_into_a_step():
    radius = 0.05
    scene = Scene(1, capacity=8, pair_capacity=32)
    scene.attach_plane(0)
    tops = _stairs(scene)
    mass = 0.5
    i = 0.4 * mass * radius * radius
    ball = scene.spawn_body(
        0,
        mass=mass,
        inertia=(i, i, i),
        position=(0.1, 0.0, tops[0] + radius),
        velocity=(1.5, 0.0, 0.0),
    )
    scene.attach_shape(ball, ShapeKind.SPHERE, (radius,))
    pools = _Pools(scene)
    row = scene.bodies.row(ball)
    worst = []

    def check(_):
        x, _, z = pools.q[row, 4:7]
        k = int(x // STEP_RUN)
        inside = radius < x - k * STEP_RUN < STEP_RUN - radius
        floor = tops[k] if 0 <= k < STEPS else 0.0
        if inside or k >= STEPS:
            worst.append(z - (floor + radius))

    pools.run(300, check)
    assert min(worst) > -5e-3
    x, _, z = pools.q[row, 4:7]
    assert x > STEPS * STEP_RUN
    assert abs(z - radius) < 2e-3


@pytest.mark.parametrize("speed", [5.0, 20.0, 50.0])
def test_a_fast_ball_does_not_pass_through_a_thin_wall(speed):
    radius = 0.05
    thickness = 0.02
    scene = Scene(1, capacity=4, pair_capacity=16, gravity=(0.0, 0.0, 0.0))
    face = 1.0 - 0.5 * thickness
    scene.attach_shape(
        None,
        ShapeKind.BOX,
        (0.5 * thickness, 0.5, 0.5),
        world=0,
        position=(1.0, 0.0, 0.0),
    )
    mass = 0.1
    i = 0.4 * mass * radius * radius
    ball = scene.spawn_body(
        0, mass=mass, inertia=(i, i, i), velocity=(speed, 0.0, 0.0)
    )
    scene.attach_shape(ball, ShapeKind.SPHERE, (radius,))
    pools = _Pools(scene)
    row = scene.bodies.row(ball)
    farthest = []
    pools.run(60, lambda _: farthest.append(pools.q[row, 4]))
    assert max(farthest) < face - radius + 5e-3
    assert pools.v[row, 3] <= 1e-6, "the wall turned the ball back"


def test_a_resting_box_keeps_still_awake_for_three_thousand_steps():
    scene = Scene(1, capacity=2, pair_capacity=4)
    scene.sleep = SleepOptions(time=0.0)
    scene.attach_plane(0)
    start = np.array([0.0, 0.0, HALF])
    body = _box(scene, 0, start)
    pools = _Pools(scene)
    pools.run(3000)
    _assert_rest(pools, [body], [start], 1e-4, speed=1e-6)

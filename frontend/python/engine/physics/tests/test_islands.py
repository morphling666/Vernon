"""The pools' contact step against the cooked step: a free body on a plane follows the one-link world's trajectory
to the solver's tolerance, since both solve the same SAP problem in the same coordinates; and stacks make islands
whose cones hold their weight."""

import numpy as np
import pytest
import vernon_dsl as vd
from engine.physics.bodies import Scene, SleepOptions
from engine.physics.islands import (
    STAT_CG_ITERATIONS,
    STAT_ISLANDS,
    STAT_ITERATIONS,
    STAT_ITERATIVE,
    STAT_LARGEST,
    STAT_RESTING,
    STAT_UNMERGED,
    ContactStep,
)
from engine.physics.model import SolverOptions
from engine.physics.template import (
    GRAVITY,
    JointType,
    Material,
    ShapeKind,
    TemplateBuilder,
)
from physics_harness import Runner

ANGULAR = slice(0, 3)
LINEAR = slice(3, 6)


class PoolRunner:
    def __init__(
        self, scene: Scene, dt: float, substeps: int = 1, **options
    ) -> None:
        scene.write_settings(dt, substeps)
        self.scene = scene
        self.step = ContactStep.for_scene(scene, substeps, **options)
        self.arguments = scene.step_arguments()

    @property
    def q(self) -> np.ndarray:
        return self.scene.bodies.storages["q"].to_numpy().astype(np.float64)

    @property
    def v(self) -> np.ndarray:
        return self.scene.bodies.storages["v"].to_numpy().astype(np.float64)

    @property
    def stats(self) -> np.ndarray:
        return self.scene.contact_stats.to_numpy()

    def run(self, steps: int, each=None) -> None:
        for index in range(steps):
            self.step(*self.arguments)
            if each is not None:
                each(index)


def _ball_inertia(mass, radius):
    i = 0.4 * mass * radius * radius
    return (i, i, i)


def _box_inertia(mass, half):
    x, y, z = half
    return mass / 3.0 * np.array([y * y + z * z, x * x + z * z, x * x + y * y])


def _cooked(kind, size, inertia, mass, position, material, ground):
    builder = TemplateBuilder(ground_material=ground)
    link = builder.add_link(
        "body",
        -1,
        JointType.FREE,
        mass=mass,
        inertia=inertia,
        initial=(1.0, 0.0, 0.0, 0.0, *position),
    )
    builder.add_shape(link, kind, size, material=material)
    return builder.build()


def _pool(
    kind,
    size,
    inertia,
    mass,
    position,
    material,
    ground,
    velocity=(0.0,) * 6,
    real=vd.f64,
):
    scene = Scene(1, real=real, capacity=8, pair_capacity=8)
    ground_row = scene.add_material(ground) if ground is not None else 0
    body_row = scene.add_material(material) if material is not None else 0
    scene.attach_plane(0, material=ground_row)
    body = scene.spawn_body(
        0,
        mass=mass,
        inertia=inertia,
        position=position,
        spin=velocity[ANGULAR],
        velocity=velocity[LINEAR],
    )
    scene.attach_shape(body, kind, size, material=body_row)
    return scene


def _match(
    kind,
    size,
    inertia,
    mass,
    position,
    steps,
    dt,
    material=None,
    ground=None,
    velocity=(0.0,) * 6,
):
    """Both steps' trajectories of one body on the plane, per step (q, v)."""
    cooked = Runner(
        _cooked(kind, size, inertia, mass, position, material, ground), dt=dt
    )
    cooked.set_state(v=np.asarray(velocity))
    pool = PoolRunner(
        _pool(kind, size, inertia, mass, position, material, ground, velocity),
        dt,
    )
    expected = []
    found = []
    cooked.run(
        steps,
        each=lambda _: expected.append(
            np.concatenate([cooked.q[0], cooked.v[0]])
        ),
    )
    pool.run(
        steps,
        each=lambda _: found.append(np.concatenate([pool.q[0], pool.v[0]])),
    )
    assert pool.stats[STAT_UNMERGED] == 0
    return np.array(expected), np.array(found), pool


def test_ball_and_box_settle_as_the_cooked_step():
    cases = (
        (ShapeKind.SPHERE, (0.1,), _ball_inertia(1.0, 0.1), (0.0, 0.0, 0.3)),
        (
            ShapeKind.BOX,
            (0.1, 0.1, 0.1),
            _box_inertia(1.0, (0.1, 0.1, 0.1)),
            (0.0, 0.0, 0.15),
        ),
    )
    for kind, size, inertia, position in cases:
        expected, found, pool = _match(
            kind, size, inertia, 1.0, position, 150, 0.01
        )
        np.testing.assert_allclose(found, expected, atol=1e-8)
        assert abs(found[-1, 6] - 0.1) < 1e-3
        # The cones' normal impulses over the substep carry the weight.
        normal = pool.scene.contact_impulses()[:, 0].sum()
        np.testing.assert_allclose(normal, GRAVITY * 0.01, rtol=1e-2)


def test_sliding_box_matches_the_cooked_friction():
    friction = Material(friction=0.4)
    half = (0.1, 0.1, 0.1)
    expected, found, _ = _match(
        ShapeKind.BOX,
        half,
        _box_inertia(1.0, half),
        1.0,
        (0.0, 0.0, 0.1),
        60,
        0.005,
        material=friction,
        ground=friction,
        velocity=(0.0, 0.0, 0.0, 2.0, 0.0, 0.0),
    )
    np.testing.assert_allclose(found, expected, atol=1e-8)


def test_bounce_matches_the_cooked_restitution():
    bouncy = Material(restitution=0.5)
    expected, found, _ = _match(
        ShapeKind.SPHERE,
        (0.1,),
        _ball_inertia(1.0, 0.1),
        1.0,
        (0.0, 0.0, 1.0),
        450,
        0.002,
        material=bouncy,
        ground=bouncy,
    )
    np.testing.assert_allclose(found, expected, atol=1e-7)
    assert found[:, 12].max() > 1.0


@pytest.mark.parametrize(
    "material",
    [
        Material(friction=0.5, torsional_friction=0.01),
        Material(friction=0.5, rolling_friction=0.002),
    ],
    ids=["torsional", "rolling"],
)
def test_spin_and_roll_friction_match_the_cooked_cone(material):
    expected, found, _ = _match(
        ShapeKind.SPHERE,
        (0.1,),
        _ball_inertia(1.0, 0.1),
        1.0,
        (0.0, 0.0, 0.1),
        40,
        0.005,
        material=material,
        ground=material,
        velocity=(0.0, 10.0, 5.0, 1.0, 0.0, 0.0),
    )
    np.testing.assert_allclose(found, expected, atol=1e-8)


def _stack(scene, world, x, count, half=0.1, mass=1.0):
    """`count` boxes stacked on the plane, bottom first, as (body, shape) handles."""
    levels = []
    for level in range(count):
        body = scene.spawn_body(
            world,
            mass=mass,
            inertia=_box_inertia(mass, (half, half, half)),
            position=(x, 0.0, half + 2.0 * half * level),
        )
        levels.append(
            (body, scene.attach_shape(body, ShapeKind.BOX, (half, half, half)))
        )
    return levels


def test_stacks_rest_as_islands_holding_their_weight():
    scene = Scene(2, capacity=16, pair_capacity=64)
    planes = [scene.shapes.row(scene.attach_plane(world)) for world in range(2)]
    stacks = [
        _stack(scene, 0, 0.0, 3),
        _stack(scene, 0, 1.0, 2),
        _stack(scene, 1, 0.0, 4),
    ]
    runner = PoolRunner(scene, 0.01)
    runner.run(100)
    stats = runner.stats
    assert stats[STAT_UNMERGED] == 0
    assert stats[STAT_ISLANDS] == 3
    assert stats[STAT_LARGEST] == 4
    assert stats[STAT_ITERATIVE] == 0
    q = runner.q
    v = runner.v
    for stack in stacks:
        base = q[scene.bodies.row(stack[0][0])]
        for level, (body, _) in enumerate(stack):
            row = scene.bodies.row(body)
            np.testing.assert_allclose(
                q[row, 4:7] - base[4:7], (0.0, 0.0, 0.2 * level), atol=2e-3
            )
            assert abs(q[row, 6] - (0.1 + 0.2 * level)) < 2e-3
            assert np.abs(v[row]).max() < 1e-3
    # The plane's cones under each stack carry its weight over the substep.
    impulses = scene.contact_impulses()[:, 0]
    bottoms = {scene.shapes.row(stack[0][1]): len(stack) for stack in stacks}
    carried = dict.fromkeys(bottoms, 0.0)
    for p, (a, b) in enumerate(scene.candidate_pairs()):
        if a in bottoms and b in planes:
            carried[a] += impulses[4 * p : 4 * p + 4].sum()
    for shape, levels in bottoms.items():
        np.testing.assert_allclose(
            carried[shape], levels * GRAVITY * 0.01, rtol=2e-2
        )


def test_workgroup_classes_rest_stacks_holding_their_weight():
    heights = (5, 8, 10, 3)
    scene = Scene(len(heights), capacity=32, pair_capacity=128)
    planes = [
        scene.shapes.row(scene.attach_plane(world))
        for world in range(len(heights))
    ]
    stacks = [
        _stack(scene, world, 0.0, height)
        for world, height in enumerate(heights)
    ]
    runner = PoolRunner(scene, 0.01)
    runner.run(100)
    stats = runner.stats
    assert stats[STAT_UNMERGED] == 0
    assert stats[STAT_ISLANDS] == len(heights)
    assert stats[STAT_LARGEST] == max(heights)
    assert stats[STAT_ITERATIVE] == 0
    assert stats[STAT_ITERATIONS] < scene.solver.newton_iterations
    q = runner.q
    v = runner.v
    for stack in stacks:
        for level, (body, _) in enumerate(stack):
            row = scene.bodies.row(body)
            assert abs(q[row, 6] - (0.1 + 0.2 * level)) < 5e-3
            assert np.abs(v[row]).max() < 1e-3
    impulses = scene.contact_impulses()[:, 0]
    bottoms = {scene.shapes.row(stack[0][1]): len(stack) for stack in stacks}
    carried = dict.fromkeys(bottoms, 0.0)
    for p, (a, b) in enumerate(scene.candidate_pairs()):
        if a in bottoms and b in planes:
            carried[a] += impulses[4 * p : 4 * p + 4].sum()
    for shape, levels in bottoms.items():
        np.testing.assert_allclose(
            carried[shape], levels * GRAVITY * 0.01, rtol=2e-2
        )


def _tumbling_stack(levels=4):
    """Boxes dropped onto each other with gaps, the top one sliding, on a plane with friction."""
    rough = Material(friction=0.6)
    scene = Scene(1, capacity=2 * levels, pair_capacity=8 * levels)
    ground = scene.add_material(rough)
    box = scene.add_material(rough)
    scene.attach_plane(0, material=ground)
    half = 0.1
    for level in range(levels):
        body = scene.spawn_body(
            0,
            mass=1.0 + 0.5 * level,
            inertia=_box_inertia(1.0 + 0.5 * level, (half, half, half)),
            position=(0.02 * level, 0.0, half + (2.0 * half + 0.01) * level),
            velocity=(1.0, 0.0, 0.0)
            if level == levels - 1
            else (0.0, 0.0, 0.0),
        )
        scene.attach_shape(
            body, ShapeKind.BOX, (half, half, half), material=box
        )
    return scene


def _trajectories(levels, steps, class_sets, cg_tolerance=None, serial=None):
    """Per island class set, the stack's (q, v) and the stats after each step; `serial` per set, if given."""
    trajectories = []
    statistics = []
    for index, classes in enumerate(class_sets):
        options = {} if serial is None else {"serial": serial[index]}
        runner = PoolRunner(
            _tumbling_stack(levels), 0.005, island_classes=classes, **options
        )
        if cg_tolerance is not None:
            runner.step.islands.cg_tolerance = cg_tolerance
        found = []
        stats = []

        def record(_, runner=runner, found=found, stats=stats):
            found.append(np.hstack([runner.q, runner.v])[:levels].copy())
            stats.append(np.array(runner.stats))

        runner.run(steps, each=record)
        trajectories.append(np.array(found))
        statistics.append(np.array(stats))
    return trajectories, statistics


def test_the_workgroup_solve_matches_the_dense_solve():
    """One island of four bodies through the dense class and through a workgroup class: the same SAP problem."""
    # The solves sum in different orders, and a box manifold is discontinuous in the state, so past some step
    # round-off flips one; these steps stay before that.
    # The serial step, the CPU tiers', solves the workgroup class's island as a dense one.
    grouping = ((6, 12), (24, 48, 60))
    (dense, grouped, serial), statistics = _trajectories(
        4,
        60,
        (((6, 12, 24), (48, 60)), grouping, grouping),
        serial=(False, False, True),
    )
    assert (statistics[0][:, STAT_ITERATIVE] == 0).all()
    assert statistics[0][:, STAT_ITERATIONS].max() > 3
    np.testing.assert_array_equal(statistics[1], statistics[0])
    np.testing.assert_allclose(grouped, dense, rtol=0, atol=1e-10)
    np.testing.assert_array_equal(statistics[2], statistics[0])
    np.testing.assert_array_equal(serial, dense)


def test_the_conjugate_gradient_solve_matches_the_workgroup_solve():
    """One island of six bodies through a workgroup class and through conjugate gradients."""
    (grouped, iterative), statistics = _trajectories(
        6, 40, (((6, 12, 24), (36, 60)), ((6, 12, 18), (24, 30)))
    )
    assert (statistics[0][:, STAT_ITERATIVE] == 0).all()
    assert (statistics[1][:, STAT_ITERATIVE] == 1).all()
    assert statistics[1][:, STAT_ITERATIONS].max() > 3
    assert statistics[1][:, STAT_CG_ITERATIONS].max() > 1
    np.testing.assert_array_equal(
        statistics[1][:, STAT_ITERATIONS], statistics[0][:, STAT_ITERATIONS]
    )
    np.testing.assert_allclose(iterative, grouped, rtol=0, atol=1e-9)


def test_the_serial_step_matches_the_parallel_one():
    """The CPU tiers' serial step, one lane per iterative island and serial sorts, against the GPU tiers' full
    workgroups and parallel sorts: only the order of the lanes' partial sums differs."""
    iterative = ((6, 12, 18), (24, 30))
    (wide, narrow), statistics = _trajectories(
        6, 40, (iterative, iterative), serial=(False, True)
    )
    assert (statistics[1][:, STAT_ITERATIVE] == 1).all()
    assert statistics[1][:, STAT_CG_ITERATIONS].max() > 1
    np.testing.assert_array_equal(
        statistics[1][:, STAT_ITERATIONS], statistics[0][:, STAT_ITERATIONS]
    )
    np.testing.assert_allclose(narrow, wide, rtol=0, atol=1e-9)


def test_a_crude_conjugate_gradient_solve_still_converges():
    """Conjugate gradients stopped at half the gradient's residual still give descent directions, so Newton reaches
    its tolerance, in more iterations, and the trajectories stay with the workgroup solve's."""
    (grouped, iterative), statistics = _trajectories(
        6,
        40,
        (((6, 12, 24), (36, 60)), ((6, 12, 18), (24, 30))),
        cg_tolerance=0.5,
    )
    assert (statistics[1][:, STAT_ITERATIVE] == 1).all()
    assert (
        statistics[1][:, STAT_ITERATIONS]
        < SolverOptions.for_real(vd.f64).newton_iterations
    ).all()
    assert (
        statistics[1][:, STAT_ITERATIONS].sum()
        > 2 * statistics[0][:, STAT_ITERATIONS].sum()
    )
    np.testing.assert_allclose(iterative, grouped, rtol=0, atol=1e-4)


@pytest.mark.parametrize("real", [vd.f64, vd.f32], ids=["f64", "f32"])
def test_islands_past_the_bounded_classes_rest_holding_their_weight(real):
    """An eleven box stack and a pile of twenty boxes, two layers of three by three and two on top, solved by
    conjugate gradients; every step's Newton loop converges within its limit at either precision's CG tolerance."""
    scene = Scene(2, real=real, capacity=32, pair_capacity=256)
    planes = [scene.shapes.row(scene.attach_plane(world)) for world in range(2)]
    stack = _stack(scene, 0, 0.0, 11)
    half = 0.1
    pile = []
    for level, cells in enumerate(
        ([(x, y) for x in range(3) for y in range(3)],) * 2
        + ([(0.5, 1.0), (1.5, 1.0)],)
    ):
        for x, y in cells:
            body = scene.spawn_body(
                1,
                mass=1.0,
                inertia=_box_inertia(1.0, (half, half, half)),
                position=(
                    2.0 * half * x,
                    2.0 * half * y,
                    half + 2.0 * half * level,
                ),
            )
            pile.append(
                (
                    body,
                    scene.attach_shape(body, ShapeKind.BOX, (half, half, half)),
                )
            )
    runner = PoolRunner(scene, 0.01)
    history = []
    runner.run(60, each=lambda _: history.append(np.array(runner.stats)))
    history = np.array(history)
    assert (history[:, STAT_UNMERGED] == 0).all()
    assert (history[:, STAT_ISLANDS] == 2).all()
    assert (history[:, STAT_LARGEST] == len(pile)).all()
    # Both rest from the start, so they sleep after the sleep time; the last steps solve nothing.
    awake = int(scene.sleep.time / 0.01)
    assert (history[:awake, STAT_ITERATIVE] == 2).all()
    assert (
        history[:awake, STAT_ITERATIONS] < scene.solver.newton_iterations
    ).all()
    assert history[-1, STAT_RESTING] == 2
    assert runner.scene.asleep()[: len(stack) + len(pile)].all()
    q = runner.q
    v = runner.v
    for level, (body, _) in enumerate(stack):
        row = scene.bodies.row(body)
        assert abs(q[row, 6] - (0.1 + 0.2 * level)) < 5e-3
        assert np.abs(v[row]).max() < 1e-3
    for body, _ in pile:
        assert np.abs(v[scene.bodies.row(body)]).max() < 1e-3
    # The plane's cones under each island carry its weight over the substep.
    impulses = scene.contact_impulses()[:, 0]
    world_of = {scene.shapes.row(stack[0][1]): 0} | {
        scene.shapes.row(shape): 1 for _, shape in pile[:9]
    }
    carried = [0.0, 0.0]
    for p, (a, b) in enumerate(scene.candidate_pairs()):
        if a in world_of and b in planes:
            carried[world_of[a]] += impulses[4 * p : 4 * p + 4].sum()
    np.testing.assert_allclose(
        carried,
        [len(stack) * GRAVITY * 0.01, len(pile) * GRAVITY * 0.01],
        rtol=2e-2,
    )


def _rows(scene, levels):
    return [scene.bodies.row(body) for body, _ in levels]


def test_a_sleeping_stack_keeps_still_wakes_when_hit_and_sleeps_again():
    """A box falls from high enough that the stack below it sleeps first; its landing wakes the stack."""
    scene = Scene(1, capacity=8, pair_capacity=32)
    scene.attach_plane(0)
    stack = _stack(scene, 0, 0.0, 3)
    dropped = scene.spawn_body(
        0,
        mass=1.0,
        inertia=_box_inertia(1.0, (0.1, 0.1, 0.1)),
        position=(0.02, 0.0, 4.0),
    )
    scene.attach_shape(dropped, ShapeKind.BOX, (0.1, 0.1, 0.1))
    runner = PoolRunner(scene, 0.01)
    runner.run(62)
    asleep = scene.asleep()
    assert (
        asleep[_rows(scene, stack)].all()
        and not asleep[scene.bodies.row(dropped)]
    )
    still = runner.q[_rows(scene, stack)]
    runner.run(5)
    np.testing.assert_array_equal(runner.q[_rows(scene, stack)], still)
    assert (runner.v[_rows(scene, stack)] == 0.0).all()
    assert runner.stats[STAT_RESTING] == 1

    woken = []
    runner.run(
        30,
        each=lambda _: woken.append(
            not scene.asleep()[_rows(scene, stack)].any()
        ),
    )
    assert any(woken)
    runner.run(100)
    levels = [*stack, (dropped, None)]
    assert scene.asleep()[_rows(scene, levels)].all()
    q = runner.q
    for level, row in enumerate(_rows(scene, levels)):
        assert abs(q[row, 6] - (0.1 + 0.2 * level)) < 5e-3


def test_despawning_a_support_wakes_only_its_world():
    scene = Scene(2, capacity=8, pair_capacity=32)
    for world in range(2):
        scene.attach_plane(world)
    stacks = [_stack(scene, world, 0.0, 2) for world in range(2)]
    runner = PoolRunner(scene, 0.01)
    runner.run(70)
    assert scene.asleep()[
        _rows(scene, stacks[0]) + _rows(scene, stacks[1])
    ].all()
    still = runner.q[_rows(scene, stacks[1])]
    scene.despawn_body(stacks[0][0][0])
    assert not scene.asleep()[_rows(scene, stacks[0][1:])].any()
    assert scene.asleep()[_rows(scene, stacks[1])].all()
    runner.arguments = scene.step_arguments()
    runner.run(60)
    top = scene.bodies.row(stacks[0][1][0])
    assert abs(runner.q[top, 6] - 0.1) < 5e-3
    np.testing.assert_array_equal(runner.q[_rows(scene, stacks[1])], still)


def _slide_joints(mass, radius, position, material):
    """A sphere on x, y and z slide joints, its mass on the last link: a particle as joints make one."""
    builder = TemplateBuilder(ground_material=material)
    parent = -1
    for axis in range(3):
        unit = np.eye(3)[axis]
        parent = builder.add_link(
            "xyz"[axis],
            parent,
            JointType.PRISMATIC,
            mass=mass if axis == 2 else 0.0,
            inertia=np.zeros(3),
            axis=unit,
            initial=(position[axis],),
        )
    builder.add_shape(parent, ShapeKind.SPHERE, (radius,), material=material)
    return builder.build()


def test_a_particle_matches_a_body_on_three_slide_joints():
    """A sliding particle and a sphere on slide joints pose the same SAP problem: three dofs of mass m, rows with no
    angular part, so no spin or roll rows on a rough plane."""
    rough = Material(
        friction=0.4, torsional_friction=0.01, rolling_friction=0.002
    )
    dt = 0.005
    cooked = Runner(_slide_joints(1.0, 0.1, (0.0, 0.0, 0.1), rough), dt=dt)
    cooked.set_state(v=np.array([2.0, 0.0, 0.0]))
    scene = Scene(1, capacity=8, pair_capacity=8)
    scene.sleep = SleepOptions(time=0.0)
    row = scene.add_material(rough)
    scene.attach_plane(0, material=row)
    turned = (np.cos(0.3), 0.0, np.sin(0.3), 0.0)
    particle = scene.spawn_particle(
        0,
        mass=1.0,
        position=(0.0, 0.0, 0.1),
        rotation=turned,
        velocity=(2.0, 0.0, 0.0),
    )
    scene.attach_shape(particle, ShapeKind.SPHERE, (0.1,), material=row)
    pool = PoolRunner(scene, dt)
    expected = []
    found = []
    cooked.run(
        120,
        each=lambda _: expected.append(
            np.concatenate([cooked.q[0], cooked.v[0]])
        ),
    )
    pool.run(
        120,
        each=lambda _: found.append(
            np.concatenate([pool.q[0, 4:7], pool.v[0, 3:6]])
        ),
    )
    scene.validate(device=True)
    np.testing.assert_allclose(found, expected, atol=1e-8)
    assert abs(found[-1][3]) < 1e-3 < abs(found[0][3])
    np.testing.assert_array_equal(
        pool.q[0, 0:4],
        np.asarray(turned, dtype=np.float64) / np.linalg.norm(turned),
    )
    np.testing.assert_array_equal(pool.v[0, 0:3], 0.0)


@pytest.mark.parametrize("real", [vd.f64, vd.f32], ids=["f64", "f32"])
def test_a_particle_rests_on_a_box_without_turning(real):
    """A particle dropped on a box rests on it: the cone keeps the box's turning rows and the particle has none."""
    rough = Material(
        friction=0.4, torsional_friction=0.01, rolling_friction=0.002
    )
    scene = Scene(1, real=real, capacity=8, pair_capacity=16)
    scene.sleep = SleepOptions(time=0.0)
    row = scene.add_material(rough)
    scene.attach_plane(0, material=row)
    box = scene.spawn_body(
        0,
        mass=2.0,
        inertia=_box_inertia(2.0, (0.2, 0.2, 0.1)),
        position=(0.0, 0.0, 0.1),
    )
    scene.attach_shape(box, ShapeKind.BOX, (0.2, 0.2, 0.1), material=row)
    resting = scene.spawn_particle(
        0, mass=0.5, position=(0.05, 0.0, 0.3), velocity=(0.3, 0.0, 0.0)
    )
    scene.attach_shape(resting, ShapeKind.SPHERE, (0.05,), material=row)
    runner = PoolRunner(scene, 0.005)
    runner.run(150)
    scene.validate(device=True)
    r = scene.bodies.row(resting)
    np.testing.assert_array_equal(runner.q[r, 0:4], (1.0, 0.0, 0.0, 0.0))
    np.testing.assert_array_equal(runner.v[r, 0:3], 0.0)
    assert abs(runner.q[r, 6] - 0.25) < 2e-3
    assert np.abs(runner.v[r]).max() < 1e-3
    assert np.abs(runner.v[scene.bodies.row(box)]).max() < 1e-3


def _mixed_island():
    """Two boxes stacked on a plane with two particles resting on top: one island of 18 dofs."""
    scene = Scene(1, capacity=8, pair_capacity=32)
    scene.sleep = SleepOptions(time=0.0)
    rough = scene.add_material(Material(friction=0.5, torsional_friction=0.01))
    scene.attach_plane(0, material=rough)
    for level in range(2):
        body = scene.spawn_body(
            0,
            mass=1.0,
            inertia=_box_inertia(1.0, (0.1, 0.1, 0.1)),
            position=(0.01 * level, 0.0, 0.1 + 0.2 * level),
        )
        scene.attach_shape(body, ShapeKind.BOX, (0.1, 0.1, 0.1), material=rough)
    for x in (-0.05, 0.05):
        particle = scene.spawn_particle(0, mass=0.3, position=(x, 0.02, 0.45))
        scene.attach_shape(particle, ShapeKind.SPHERE, (0.05,), material=rough)
    return scene


def test_an_island_with_particles_solves_alike_in_every_class():
    """An island of free bodies and particles through the dense class, a workgroup class and conjugate gradients."""
    trajectories = []
    statistics = []
    for classes in (
        ((6, 12, 24), (48, 60)),
        ((3, 6), (12, 24, 48)),
        ((3, 6, 9), (12, 15)),
    ):
        runner = PoolRunner(_mixed_island(), 0.005, island_classes=classes)
        runner.step.islands.cg_tolerance = 1e-12
        found = []
        stats = []

        def record(_, runner=runner, found=found, stats=stats):
            found.append(np.hstack([runner.q, runner.v])[:4].copy())
            stats.append(np.array(runner.stats))

        runner.run(40, each=record)
        runner.scene.validate(device=True)
        trajectories.append(np.array(found))
        statistics.append(np.array(stats))
    dense, grouped, iterative = trajectories
    assert (statistics[0][:, STAT_ITERATIVE] == 0).all()
    assert (statistics[1][:, STAT_ITERATIVE] == 0).all()
    assert (statistics[2][:, STAT_ITERATIVE] == 1).all()
    assert statistics[0][:, STAT_ITERATIONS].max() > 1
    np.testing.assert_allclose(grouped, dense, rtol=0, atol=1e-10)
    np.testing.assert_allclose(iterative, dense, rtol=0, atol=1e-9)
    # The particles keep their rotation and never spin.
    np.testing.assert_array_equal(
        dense[:, 2:4, 0:4], np.broadcast_to([1.0, 0.0, 0.0, 0.0], (40, 2, 4))
    )
    np.testing.assert_array_equal(dense[:, 2:4, 7:10], 0.0)


def test_a_zero_sleep_time_never_sleeps():
    scene = Scene(1, capacity=8, pair_capacity=32)
    scene.sleep = SleepOptions(time=0.0)
    scene.attach_plane(0)
    stack = _stack(scene, 0, 0.0, 2)
    runner = PoolRunner(scene, 0.01)
    runner.run(80)
    assert not scene.asleep()[_rows(scene, stack)].any()
    assert runner.stats[STAT_RESTING] == 0

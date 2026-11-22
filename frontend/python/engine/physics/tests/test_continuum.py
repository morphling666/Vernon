"""The continuum's MLS-MPM step (`mpm.py`) and its materials (`continuum_cook.py`): exact ballistic motion and
conserved momentum off the ground, an elastic cube landing on the ground and keeping its shape, bit-identical
repeats, a liquid column spreading, sand returning to Mohr-Coulomb's surface and piling steeper the higher its
friction angle, clay keeping the sag its
weight yields it to while elastic material springs back, snow compacting, and the grid's lost-point and
block-overflow counts; and its coupling to rigid bodies (`coupling.py`): a dense box resting on sand but sinking
through liquid, a light one floating, and static walls holding the bed."""

from typing import Annotated

import numpy as np
import vernon_dsl as vd
from engine.physics import reference
from engine.physics.bodies import Scene
from engine.physics.continuum import MATERIAL_FIELDS, project_strain
from engine.physics.continuum_cook import (
    Clay,
    ContinuumBody,
    Elastic,
    Liquid,
    Sand,
    Snow,
    box_points,
    cook_continuum,
)
from engine.physics.cook import add_robot
from engine.physics.coupling import Continuum, PoolCoupling
from engine.physics.deformable_contact import BODY_CENTER
from engine.physics.mpm import ContinuumOptions, ContinuumWorld
from engine.physics.template import (
    ACT_CONTROL,
    ACT_KP,
    ACT_KV,
    DOF_ARMATURE,
    GRAVITY,
    JointType,
    Material,
    MotorControl,
    ShapeKind,
    TemplateBuilder,
)
from physics_harness import ASSETS, Runner

SPACING = 0.05
STEP = 0.002


def _world(
    material, low, high, velocity=(0.0, 0.0, 0.0), spacing=SPACING, **options
) -> ContinuumWorld:
    cooked = cook_continuum(
        [ContinuumBody(box_points(low, high, spacing), material, velocity)],
        spacing,
    )
    return ContinuumWorld(cooked, options=ContinuumOptions(**options))


def _run(world: ContinuumWorld, steps: int) -> None:
    for _ in range(steps):
        world.step(STEP)


def test_ballistic_motion_is_exact():
    world = _world(
        Elastic(),
        (0.0, 0.0, 0.0),
        (0.2, 0.2, 0.2),
        velocity=(0.3, -0.2, 1.0),
        ground=None,
    )
    start = world.positions
    _run(world, 10)
    n = 10 * world.substeps
    h = world.h
    gravity = np.array(ContinuumOptions().gravity)
    expected = (
        start
        + n * h * np.array([0.3, -0.2, 1.0])
        + 0.5 * n * (n + 1) * h * h * gravity
    )
    np.testing.assert_allclose(world.positions, expected, atol=1e-10)
    np.testing.assert_allclose(
        world.velocities,
        np.tile([0.3, -0.2, 1.0] + n * h * gravity, (start.shape[0], 1)),
    )
    assert world.stats()["contacts"] == 0


def test_spinning_cube_conserves_momentum():
    world = _world(
        Elastic(),
        (-0.1, -0.1, -0.1),
        (0.1, 0.1, 0.1),
        ground=None,
        gravity=(0.0, 0.0, 0.0),
    )
    x = world.positions
    spin = np.array([0.0, 0.0, 2.0])
    drift = np.array([0.1, 0.0, 0.0])
    world.set_state(
        velocities=drift + np.cross(spin, x),
        affine=np.tile(np.cross(spin, -np.eye(3)), (len(x), 1, 1)),
    )
    mass = world.cooked.mass[:, None]
    momentum = (mass * world.velocities).sum(axis=0)
    angular = (mass * np.cross(x, world.velocities)).sum(axis=0)
    _run(world, 20)
    np.testing.assert_allclose(
        (mass * world.velocities).sum(axis=0), momentum, atol=1e-12
    )
    turned = (mass * np.cross(world.positions, world.velocities)).sum(axis=0)
    np.testing.assert_allclose(turned, angular, rtol=2e-3, atol=1e-6)


def test_elastic_cube_lands_and_keeps_its_shape():
    low, high = np.array([0.0, 0.0, 0.05]), np.array([0.2, 0.2, 0.25])
    world = _world(Elastic(), low, high)
    _run(world, 200)
    x = world.positions
    assert x[:, 2].min() > -2e-3
    assert world.stats()["contacts"] > 0
    extent = x.max(axis=0) - x.min(axis=0)
    np.testing.assert_allclose(
        extent[:2], (high - low)[:2] - SPACING / 2, rtol=0.1
    )
    np.testing.assert_allclose(
        x[:, :2].mean(axis=0), 0.5 * (low + high)[:2], atol=5e-3
    )
    assert np.all(np.isfinite(world.deformations))


def test_repeats_are_bit_identical():
    runs = []
    for _ in range(2):
        world = _world(
            Elastic(),
            (0.0, 0.0, 0.02),
            (0.15, 0.15, 0.17),
            velocity=(0.2, 0.0, -0.5),
        )
        _run(world, 40)
        runs.append((world.positions, world.velocities))
    assert np.array_equal(runs[0][0], runs[1][0])
    assert np.array_equal(runs[0][1], runs[1][1])


def test_liquid_column_spreads():
    low, high = np.array([0.0, 0.0, 0.0]), np.array([0.1, 0.1, 0.3])
    world = _world(Liquid(), low, high)
    _run(world, 150)
    x = world.positions
    assert x[:, 2].min() > -2e-3
    assert x[:, 2].max() < 0.5 * high[2]
    assert np.ptp(x[:, 0]) > 2.0 * (high - low)[0]


def _pile_height(friction_angle: float) -> float:
    world = _world(
        Sand(friction_angle=friction_angle), (0.0, 0.0, 0.0), (0.1, 0.1, 0.3)
    )
    _run(world, 150)
    x = world.positions
    assert x[:, 2].min() > -2e-3
    return float(x[:, 2].max())


def test_sand_piles_steeper_with_more_friction():
    steep = _pile_height(45.0)
    shallow = _pile_height(15.0)
    assert steep < 0.3
    assert steep > shallow + SPACING


@vd.kernel(workgroup_size=(64, 1, 1))
def _project_strains(
    material: vd.TensorView[vd.f64, (MATERIAL_FIELDS,), vd.read],
    strains: vd.TensorView[vd.f64, (vd.dyn, 3), vd.read],
    projected: vd.TensorView[vd.f64, (vd.dyn, 3), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = gid[0]
    if i < count:
        projected[i] = project_strain(material, strains[i])


def _yield_value(stress: np.ndarray, s: float) -> np.ndarray:
    ordered = -np.sort(-stress, axis=1)
    return (ordered[:, 0] - ordered[:, 2]) + (ordered[:, 0] + ordered[:, 2]) * s


def test_sand_returns_to_mohr_coulomb():
    row = Sand().row()
    mu, lam, s = row[1], row[2], row[3]
    strains = (
        np.random.default_rng(3).normal(scale=0.01, size=(4096, 3)) - 0.004
    )
    out = vd.storage.zeros(dtype=vd.f64, shape=strains.shape)
    count = len(strains)
    _project_strains(
        vd.storage.from_numpy(row),
        vd.storage.from_numpy(strains),
        out,
        np.uint32(count),
        grid=(-(-count // 64), 1, 1),
    )
    out = out.to_numpy()

    def stress(e):
        return 2.0 * mu * e + lam * e.sum(axis=1, keepdims=True)

    compressed = strains.sum(axis=1) < 0.0
    inside = _yield_value(stress(strains), s) <= 0.0
    returned = compressed & ~inside
    assert returned.sum() > count // 4
    np.testing.assert_array_equal(
        out[compressed & inside], strains[compressed & inside]
    )
    assert np.all(out[~compressed] == 0.0)
    np.testing.assert_allclose(
        out[returned].sum(axis=1), strains[returned].sum(axis=1), atol=1e-15
    )
    scale = np.abs(stress(strains[returned])).max(axis=1)
    value = _yield_value(stress(out[returned]), s)
    assert np.all(value <= 1e-9 * scale)
    assert np.mean(value > -1e-9 * scale) > 0.99
    for i in range(3):
        for j in range(3):
            above = strains[returned, i] > strains[returned, j]
            assert np.all(
                out[returned][above, i] >= out[returned][above, j] - 1e-15
            )


def test_clay_keeps_its_sag():
    low, high = (0.0, 0.0, 0.0), (0.2, 0.2, 0.3)
    clay = _world(Clay(young=2e5, yield_stress=5e2), low, high)
    elastic = _world(Elastic(young=2e5, density=1500.0), low, high)
    _run(clay, 150)
    _run(elastic, 150)
    assert (
        clay.positions[:, 2].max() < elastic.positions[:, 2].max() - SPACING / 2
    )


def test_snow_compacts_landing():
    world = _world(
        Snow(), (0.0, 0.0, 0.05), (0.2, 0.2, 0.25), velocity=(0.0, 0.0, -2.0)
    )
    _run(world, 60)
    assert world.plastic.min() < 0.99
    assert world.positions[:, 2].min() > -2e-3


def test_lost_points_and_full_grids_are_counted():
    world = _world(Elastic(), (0.0, 0.0, 0.05), (0.2, 0.2, 0.25))
    far = world.positions
    far[0] = (500.0, 0.0, 0.0)
    world.set_state(positions=far)
    _run(world, 1)
    assert world.stats()["lost"] >= 1
    assert np.all(np.isfinite(world.positions[1:]))

    cooked = cook_continuum(
        [
            ContinuumBody(
                box_points((0.0, 0.0, 0.0), (0.4, 0.4, 0.4), SPACING), Elastic()
            )
        ],
        SPACING,
    )
    small = ContinuumWorld(
        cooked, options=ContinuumOptions(ground=None), blocks=4
    )
    _run(small, 1)
    assert small.stats()["blocks"] > 4


BED_SPACING = 0.04
BED_SIDE = 0.32
BED_DEPTH = 0.12
BOX_HALF = 0.06
COUPLED_STEP = 0.004


def _drop_on_bed(
    material, density: float, seconds: float = 1.0, depth: float = BED_DEPTH
):
    """A box of `density` dropped onto a walled bed of `material` `depth` deep; the box's final height and velocity,
    the bed's top away from the box, and the share of the bed's points outside the walls."""
    cooked = cook_continuum(
        [
            ContinuumBody(
                box_points(
                    (-BED_SIDE / 2, -BED_SIDE / 2, 0.0),
                    (BED_SIDE / 2, BED_SIDE / 2, depth),
                    BED_SPACING,
                ),
                material,
            )
        ],
        BED_SPACING,
    )
    scene = Scene(1, real=vd.f64, capacity=16, pair_capacity=16)
    grip = scene.add_material(Material(friction=0.5))
    mass = density * (2 * BOX_HALF) ** 3
    body = scene.spawn_body(
        0,
        mass=mass,
        inertia=np.eye(3) * mass * (2 * BOX_HALF) ** 2 / 6.0,
        position=(0.0, 0.0, depth + BOX_HALF + 0.01),
    )
    shapes = [
        scene.attach_shape(
            body, ShapeKind.BOX, np.full(3, BOX_HALF), material=grip
        )
    ]
    wall = 0.05
    for axis in range(2):
        for sign in (-1.0, 1.0):
            size = np.array(
                [BED_SIDE / 2 + 2 * wall, BED_SIDE / 2 + 2 * wall, 0.15]
            )
            size[axis] = wall
            position = np.zeros(3)
            position[axis] = sign * (BED_SIDE / 2 + wall)
            position[2] = 0.15
            shapes.append(
                scene.attach_shape(
                    None,
                    ShapeKind.BOX,
                    size,
                    world=0,
                    position=position,
                    material=grip,
                )
            )
    coupling = PoolCoupling(scene, shapes, Continuum(cooked))
    speeds = []
    steps = int(round(seconds / COUPLED_STEP))
    for step in range(steps):
        coupling.step(COUPLED_STEP)
        if step >= steps - 25:
            speeds.append(
                scene.bodies.storages["v"].to_numpy()[
                    scene.bodies.row(body), 3:6
                ]
            )
    height = float(
        scene.bodies.storages["q"].to_numpy()[scene.bodies.row(body), 6]
    )
    x = coupling.solver.positions
    away = ~(np.abs(x[:, :2]) < BOX_HALF + BED_SPACING).all(axis=1)
    outside = float(
        (np.abs(x[:, :2]) > BED_SIDE / 2 + BED_SPACING / 2).any(axis=1).mean()
    )
    return height, np.mean(speeds, axis=0), float(x[away, 2].max()), outside


def test_a_dense_box_rests_on_sand_but_sinks_through_liquid():
    on_sand, still, sand_top, sand_out = _drop_on_bed(Sand(), 3000.0)
    # The liquid under the box squeezes out at about 1 cm/s, so it passes 2 cells under the surface after 1.4 s.
    in_liquid, _, liquid_top, liquid_out = _drop_on_bed(
        Liquid(), 3000.0, seconds=2.0
    )
    assert abs(on_sand - BOX_HALF - sand_top) < BED_SPACING
    assert np.linalg.norm(still) < 0.05
    assert in_liquid - BOX_HALF < BED_SPACING
    assert in_liquid - BOX_HALF < liquid_top - 2 * BED_SPACING
    assert sand_out == 0
    assert liquid_out < 0.01


def test_a_light_box_floats_on_liquid():
    # Over a bed three cells deep the box's contact nodes overlap the floor's, and the solve holds it on the floor
    # through them. The box presses a patch about a spacing wider than itself, so it floats about 3.4 cm deep rather
    # than 6, and still settles at 1 s.
    depth = 6 * BED_SPACING
    height, still, top, _ = _drop_on_bed(
        Liquid(), 500.0, seconds=2.0, depth=depth
    )
    bottom = height - BOX_HALF
    assert bottom > depth / 2
    assert bottom < top - BED_SPACING / 4
    assert np.linalg.norm(still) < 0.05


def test_an_articulated_box_rests_on_sand():
    cooked = cook_continuum(
        [
            ContinuumBody(
                box_points(
                    (-BED_SIDE / 2, -BED_SIDE / 2, 0.0),
                    (BED_SIDE / 2, BED_SIDE / 2, BED_DEPTH),
                    BED_SPACING,
                ),
                Sand(),
            )
        ],
        BED_SPACING,
    )
    mass = 3000.0 * (2 * BOX_HALF) ** 3
    inertia = mass * (2 * BOX_HALF) ** 2 / 6.0
    builder = TemplateBuilder()
    link = builder.add_link(
        "box",
        -1,
        JointType.FREE,
        mass=mass,
        inertia=(inertia, inertia, inertia),
        initial=(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, BED_DEPTH + BOX_HALF + 0.01),
    )
    builder.add_shape(
        link,
        ShapeKind.BOX,
        np.full(3, BOX_HALF),
        material=Material(friction=0.5),
    )
    runner = Runner(
        builder.build(), 1, dt=COUPLED_STEP, substeps=1, real=vd.f64
    )
    coupling = PoolCoupling(runner.scene, runner.shapes[0], Continuum(cooked))
    speeds = []
    for step in range(250):
        coupling.step(COUPLED_STEP)
        if step >= 225:
            speeds.append(runner.v[0, :6].copy())
    q = runner.q[0]
    x = coupling.solver.positions
    away = ~(np.abs(x[:, :2]) < BOX_HALF + BED_SPACING).all(axis=1)
    assert abs(q[6] - BOX_HALF - x[away, 2].max()) < BED_SPACING
    assert np.linalg.norm(q[4:6]) < 0.01
    assert np.linalg.norm(np.mean(speeds, axis=0)) < 0.05


LITTLEDOG = (
    ASSETS
    / "builtin"
    / "robotics"
    / "urdf"
    / "littledog"
    / "littledog.robot.json"
)


def test_articulation_tables_match_the_reference():
    builder = TemplateBuilder()
    add_robot(builder, LITTLEDOG, position=(0.0, 0.0, 2.0))
    template = builder.build()
    runner = Runner(template, 1, dt=1e-6, substeps=1, real=vd.f64)
    rng = np.random.default_rng(3)
    q = runner.q[0].copy()
    q[0:4] = rng.normal(size=4)
    q[0:4] /= np.linalg.norm(q[0:4])
    q[7:] = rng.uniform(-0.5, 0.5, size=q.size - 7)
    runner.set_state(q=q, v=rng.normal(size=template.dof_count))
    shapes = [
        i
        for i, shape in enumerate(template.shapes)
        if template.links[shape.link].name.endswith("lower_leg")
    ]
    cooked = cook_continuum(
        [
            ContinuumBody(
                box_points((0.0, 0.0, 0.0), (0.1, 0.1, 0.1), 0.05), Sand()
            )
        ],
        0.05,
    )
    coupling = PoolCoupling(
        runner.scene, [runner.shapes[0][i] for i in shapes], Continuum(cooked)
    )
    coupling.step(1e-6)
    system = coupling.solver.system_solve
    n = template.dof_count
    assert system.dofs.to_numpy()[0] == n
    mass = system.mass.to_numpy()[0]
    kinematics = reference.forward_kinematics(template, q)
    expected = reference.mass_matrix(template, kinematics)
    expected[np.diag_indices(n)] += template.dof_parameters()[:n, DOF_ARMATURE]
    rows, cols = np.tril_indices(n)
    np.testing.assert_allclose(
        mass[rows * (rows + 1) // 2 + cols],
        expected[rows, cols],
        rtol=1e-3,
        atol=1e-6,
    )
    links = list(dict.fromkeys(template.shapes[index].link for index in shapes))
    centers = coupling.solver.body_rows[:, BODY_CENTER : BODY_CENTER + 3]
    jacobians = system.jacobian.to_numpy()
    for f, link in enumerate(links):
        np.testing.assert_allclose(
            jacobians[f, :, :n],
            reference.point_jacobian(template, kinematics, link, centers[f]),
            atol=1e-4,
        )


SAND_SPACING = 0.03
SAND_DEPTH = 0.12
# LittleDog's 1 cm feet are sub-cell at this spacing and sink through the bed.
FOOT_RADIUS = 0.03
# Each rigid step runs without the sand's support; at 0.01 s that lag tips the dog over.
DOG_STEP = 0.005
STAND_SECONDS = 0.5
TROT_PERIOD = 0.4
DOG_KP = 20.0
DOG_KV = 0.5
STAND = {"hip_pitch": 0.6, "knee": -1.2}


def leg_sign(leg: str) -> float:
    """The sign of a leg's stance angles and knee lift: LittleDog's back knees bend the other way (they range over
    [-1, 3.1], the front's over [-3.1, 1]), so their pose is the front's negated. Every hip pitches about +y, so a
    trot's hip sweep keeps its sign."""
    return -1.0 if leg.startswith("back") else 1.0


BALANCE_GAIN = 1.5
BALANCE_DAMPING = 0.1
BALANCE_LIMIT = 0.5


def balance(command, legs, q, v, gain=BALANCE_GAIN, damping=BALANCE_DAMPING):
    """Adds to `command` each leg's extension against the trunk's tilt: legs on the low side (by roll and pitch, plus
    `damping` seconds of their rates) extend and the high side's shorten, by `gain` radians per radian, at most
    BALANCE_LIMIT. A leg extends by unfolding its knee and turning its hip back half as far, which keeps its foot
    under the hip for equal links. The base's quaternion is `q[0:4]` (w first), its angular velocity `v[0:3]`."""
    w, x, y, z = q[0:4]
    roll = np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0))
    roll = roll + damping * v[0]
    pitch = pitch + damping * v[1]
    for leg, dofs in legs.items():
        side = -1.0 if leg.endswith("right") else 1.0
        end = 1.0 if leg.startswith("front") else -1.0
        # Positive roll lowers the right side, positive pitch the front.
        extension = gain * (-side * roll + end * pitch)
        extension = float(np.clip(extension, -BALANCE_LIMIT, BALANCE_LIMIT))
        sign = leg_sign(leg)
        command[dofs["knee"]] += sign * extension
        command[dofs["hip_pitch"]] -= sign * 0.5 * extension
    return command


def _dog_on_sand(walk_seconds: float):
    """LittleDog standing on a bed of sand under position control, its lower legs the colliders, then trotting for
    `walk_seconds`: per step the share of its weight the sand carries, its base's (x, z) and its uprightness, and
    how far each sand point moved."""
    builder = TemplateBuilder()
    robot = add_robot(
        builder, LITTLEDOG, position=(0.0, 0.0, SAND_DEPTH + 0.21)
    )
    template = builder.build()
    for shape in template.shapes:
        if shape.kind == ShapeKind.SPHERE:
            shape.size = np.array([FOOT_RADIUS])
    weight = GRAVITY * sum(link.mass for link in template.links)
    runner = Runner(template, 1, dt=DOG_STEP, substeps=2, real=vd.f64)
    actuators = runner.parameter("actuators")
    actuated = actuators[:, :, ACT_CONTROL] == MotorControl.TORQUE
    actuators[:, :, ACT_CONTROL][actuated] = MotorControl.POSITION
    actuators[:, :, ACT_KP][actuated] = DOG_KP
    actuators[:, :, ACT_KV][actuated] = DOG_KV
    runner.write_parameter("actuators", actuators)
    legs = {}
    pose = runner.q[0].copy()
    for name, link in robot.joints.items():
        leg = name.rsplit(
            "_", 2 if name.endswith(("hip_pitch", "hip_roll")) else 1
        )[0]
        joint = name[len(leg) + 1 :]
        legs.setdefault(leg, {})[joint] = template.dof_starts[link]
        pose[template.config_starts[link]] = leg_sign(leg) * STAND.get(
            joint, 0.0
        )
    stand = np.zeros(template.dof_count)
    for leg, dofs in legs.items():
        for joint, angle in STAND.items():
            stand[dofs[joint]] = leg_sign(leg) * angle
    runner.set_state(q=pose)
    shapes = [
        i
        for i, shape in enumerate(template.shapes)
        if template.links[shape.link].name.endswith("lower_leg")
    ]
    points = box_points(
        (-0.25, -0.15, 0.0), (0.55, 0.15, SAND_DEPTH), SAND_SPACING
    )
    cooked = cook_continuum([ContinuumBody(points, Sand())], SAND_SPACING)
    coupling = PoolCoupling(
        runner.scene,
        [runner.shapes[0][i] for i in shapes],
        Continuum(cooked),
        substeps=2,
    )
    loads, bases = [], []
    stand_steps = int(round(STAND_SECONDS / DOG_STEP))
    for step in range(stand_steps + int(round(walk_seconds / DOG_STEP))):
        command = stand.copy()
        t = (step - stand_steps) * DOG_STEP
        for leg, dofs in legs.items():
            if t < 0.0:
                break
            phase = (
                t / TROT_PERIOD
                + (0.0 if leg in ("front_left", "back_right") else 0.5)
            ) % 1.0
            if phase < 0.5:
                command[dofs["hip_pitch"]] += 0.3 * (1.0 - 4.0 * phase)
                command[dofs["knee"]] -= (
                    leg_sign(leg) * 0.4 * np.sin(2.0 * np.pi * phase)
                )
            else:
                command[dofs["hip_pitch"]] += 0.3 * (4.0 * phase - 3.0)
        runner.set_command(command)
        coupling.step(DOG_STEP)
        q = runner.q[0]
        loads.append(
            coupling.solver.reactions.to_numpy()[:, 5].sum() / DOG_STEP / weight
        )
        bases.append((q[4], q[6], 1.0 - 2.0 * (q[1] ** 2 + q[2] ** 2)))
    moved = np.linalg.norm(coupling.solver.positions - cooked.positions, axis=1)
    return np.array(loads), np.array(bases), moved, stand_steps


def test_littledog_trots_on_sand():
    loads, bases, moved, stand_steps = _dog_on_sand(1.0)
    standing = slice(stand_steps - 20, stand_steps)
    # Static friction under four planted feet converges slowest; the cones' reactions run above the weight there.
    assert abs(loads[standing].mean() - 1.0) < 0.4
    assert bases[standing, 1].min() > SAND_DEPTH + 0.05
    assert bases[:, 2].min() > 0.9
    # The open-loop trot slips on 30° sand and gains about 1.1 cm in a second.
    assert bases[-1, 0] - bases[stand_steps, 0] > SAND_SPACING / 4
    assert abs(loads[stand_steps:].mean() - 1.0) < 0.2
    assert (moved > SAND_SPACING / 4).sum() > 20

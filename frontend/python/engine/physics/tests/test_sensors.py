"""The sensors against the reference kinematics and analytic readings: link poses and velocities, IMUs at rest and in
free fall, and height scans over a heightmap, in f64; then in a scene's step, contact forces holding a resting box,
an IMU at rest and height scans over the scene's plane and heightmap."""

import numpy as np
import vernon_dsl as vd
from engine.physics import reference
from engine.physics.bodies import Scene
from engine.physics.ground import Heightmap
from engine.physics.islands import ContactStep
from engine.physics.template import (
    GRAVITY,
    JointType,
    SensorOptions,
    ShapeKind,
    TemplateBuilder,
)
from physics_harness import Runner, quadruped


def test_link_poses_and_velocities_match_the_reference_kinematics():
    builder = TemplateBuilder()
    quadruped(builder, position=(0.0, 0.0, 5.0))
    template = builder.build()
    runner = Runner(template, worlds=2, dt=0.01)
    rng = np.random.default_rng(7)
    q = np.tile(runner.q[0], (2, 1))
    for world in range(2):
        rotation = rng.normal(size=4)
        q[world, 0:4] = rotation / np.linalg.norm(rotation)
        q[world, 7:] = rng.uniform(-0.5, 0.5, template.config_count - 7)
    runner.set_state(q=q, v=rng.normal(size=(2, template.dof_count)))
    runner.run()

    poses = runner.sensor("link_poses")
    velocities = runner.sensor("link_velocities")
    for world in range(2):
        q, v = runner.q[world], runner.v[world]
        kinematics = reference.forward_kinematics(template, q)
        twists = reference.link_twists(template, kinematics, v)
        for link in range(template.link_count):
            np.testing.assert_allclose(
                poses[world, link, 0:3], kinematics.positions[link], atol=1e-10
            )
            np.testing.assert_allclose(
                reference.quaternion_matrix(poses[world, link, 3:7]),
                kinematics.rotations[link],
                atol=1e-10,
            )
            arm = (
                kinematics.positions[link]
                - kinematics.positions[kinematics.roots[link]]
            )
            angular, linear = twists[link, :3], twists[link, 3:]
            np.testing.assert_allclose(
                velocities[world, link, :3], angular, atol=1e-10
            )
            np.testing.assert_allclose(
                velocities[world, link, 3:],
                linear + np.cross(angular, arm),
                atol=1e-10,
            )


def _box(height, gravity=(0.0, 0.0, -GRAVITY), rotation=(1.0, 0.0, 0.0, 0.0)):
    builder = TemplateBuilder()
    link = builder.add_link(
        "box",
        -1,
        JointType.FREE,
        mass=1.0,
        inertia=(0.01, 0.02, 0.03),
        initial=(*rotation, 0.0, 0.0, height),
    )
    builder.add_shape(link, ShapeKind.BOX, (0.1, 0.1, 0.1))
    return builder.build(gravity=gravity)


def test_imu_reads_gravity_at_rest_and_nothing_in_free_fall():
    # Mounted turned a quarter about x, so the reading's axes are not the world's.
    turn = (np.cos(np.pi / 4), np.sin(np.pi / 4), 0.0, 0.0)
    sensors = SensorOptions(imus=(("box", (0.05, 0.0, 0.0), turn),))
    resting = Runner(_box(0.1), dt=0.01, sensors=sensors)
    resting.run(100)
    mount = reference.quaternion_matrix(np.array(turn))
    reading = resting.sensor("imu")[0, 0]
    np.testing.assert_allclose(
        reading[:3], mount.T @ (0.0, 0.0, GRAVITY), atol=1e-3
    )
    np.testing.assert_allclose(reading[3:], 0.0, atol=1e-6)

    falling = Runner(_box(10.0), dt=0.01, sensors=sensors)
    spin = np.array([0.3, -0.2, 0.5])
    falling.set_state(v=np.array([*spin, 0.0, 0.0, 0.0]))
    falling.run(3)
    reading = falling.sensor("imu")[0, 0]
    rotation = reference.quaternion_matrix(falling.q[0, 0:4]) @ mount
    # A free body's spin precesses, so the expected rate is the solved one.
    np.testing.assert_allclose(
        reading[3:], rotation.T @ falling.v[0, 0:3], atol=1e-10
    )
    np.testing.assert_allclose(reading[:3], 0.0, atol=0.05)


def test_height_scan_follows_its_link_over_a_heightmap_ramp():
    slope = 0.1
    columns = np.arange(41) * 0.25 - 5.0
    heights = np.tile(slope * columns, (41, 1))
    origins = np.array(
        [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [-0.5, 0.5, 0.0]]
    )
    yaw = 0.7
    sensors = SensorOptions(ray_link="box", rays=origins)
    template = _box(
        2.0,
        gravity=(0.0, 0.0, 0.0),
        rotation=(np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)),
    )
    runner = Runner(
        template,
        dt=0.01,
        ground=Heightmap(heights=heights, cell=(0.25, 0.25)),
        sensors=sensors,
    )
    q = runner.q[0]
    q[4:7] = (0.6, -0.3, 2.0)
    runner.set_state(q=q)
    runner.run()
    turned = origins[:, 0] * np.cos(yaw) - origins[:, 1] * np.sin(yaw)
    np.testing.assert_allclose(
        runner.sensor("heights")[0],
        slope * (0.6 + turned),
        atol=1e-10,
    )


class ScenePlant:
    """`template` as the one articulation of a one-world scene on `ground` (a plane by default, else a heightmap's
    heights and cell), stepped by the contact step at 10 ms."""

    def __init__(
        self, template, sensors, *, gravity=(0.0, 0.0, -GRAVITY), heightmap=None
    ):
        self.scene = Scene(
            1,
            real=vd.f64,
            capacity=8,
            pair_capacity=16,
            gravity=gravity,
            articulation_classes=((16, 1),),
            articulation_sensors=(
                len(sensors.imus),
                sensors.ray_origins().shape[0],
            ),
        )
        if heightmap is None:
            self.scene.attach_plane(0)
        else:
            self.scene.attach_heightmap(0, *heightmap)
        self.row = self.scene.add_articulation(
            template, 0, sensors=sensors
        ).slot
        self.scene.write_settings(0.01, 1)
        self.step = ContactStep.for_scene(self.scene, 1)
        self.arguments = self.scene.step_arguments()

    def run(self, steps: int) -> None:
        for _ in range(steps):
            self.step(*self.arguments)

    def read(self, name: str) -> np.ndarray:
        return getattr(self.scene.articulations.sensors, name).to_numpy()[
            self.row
        ]


def test_scene_contact_forces_hold_a_resting_box_and_its_rays_find_the_plane():
    origins = np.array([[0.0, 0.0, 0.0], [0.3, -0.2, 0.0]])
    plant = ScenePlant(_box(0.1), SensorOptions(ray_link="box", rays=origins))
    plant.run(100)
    np.testing.assert_allclose(
        plant.read("contact_forces")[0], (0.0, 0.0, GRAVITY), atol=1e-3
    )
    np.testing.assert_allclose(plant.read("heights"), 0.0, atol=1e-6)


def test_scene_imu_reads_gravity_at_rest():
    turn = (np.cos(np.pi / 4), np.sin(np.pi / 4), 0.0, 0.0)
    plant = ScenePlant(
        _box(0.1), SensorOptions(imus=(("box", (0.05, 0.0, 0.0), turn),))
    )
    plant.run(100)
    mount = reference.quaternion_matrix(np.array(turn))
    reading = plant.read("imu")[0]
    np.testing.assert_allclose(
        reading[:3], mount.T @ (0.0, 0.0, GRAVITY), atol=1e-3
    )
    np.testing.assert_allclose(reading[3:], 0.0, atol=1e-6)


def test_scene_height_scan_follows_its_link_over_a_heightmap_ramp():
    slope = 0.1
    columns = np.arange(41) * 0.25 - 5.0
    heights = np.tile(slope * columns, (41, 1))
    origins = np.array(
        [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [-0.5, 0.5, 0.0]]
    )
    yaw = 0.7
    template = _box(2.0, rotation=(np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)))
    plant = ScenePlant(
        template,
        SensorOptions(ray_link="box", rays=origins),
        gravity=(0.0, 0.0, 0.0),
        heightmap=(heights, (0.25, 0.25)),
    )
    plant.run(1)
    origin = plant.read("link_poses")[0, 0:3]
    turned = origins[:, 0] * np.cos(yaw) - origins[:, 1] * np.sin(yaw)
    np.testing.assert_allclose(
        plant.read("heights"), slope * (origin[0] + turned), atol=1e-10
    )


def test_scene_height_scan_sees_every_shape_but_its_own_articulation():
    """Rays over a static box, a resting free box and the robot's own box, on the plane: the scan reads the boxes'
    tops and passes through its own links."""
    origins = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [-1.0, 0.0, 1.0]])
    plant = ScenePlant(_box(0.1), SensorOptions(ray_link="box", rays=origins))
    scene = plant.scene
    scene.attach_shape(
        None,
        ShapeKind.BOX,
        (0.2, 0.2, 0.15),
        world=0,
        position=(1.0, 0.0, 0.15),
    )
    free = scene.spawn_body(
        0, mass=1.0, inertia=[0.01, 0.01, 0.01], position=(-1.0, 0.0, 0.1)
    )
    scene.attach_shape(free, ShapeKind.BOX, (0.1, 0.1, 0.1))
    plant.step = ContactStep.for_scene(scene, 1)
    plant.arguments = scene.step_arguments()
    plant.run(50)
    np.testing.assert_allclose(
        plant.read("heights"), (0.0, 0.3, 0.2), atol=2e-3
    )

"""The sensors against the reference kinematics and analytic readings: link poses and velocities, IMUs at rest and in
free fall, and height scans over a heightmap, in f64."""

import numpy as np
from engine.physics import reference
from engine.physics.cook import add_robot
from engine.physics.model import Heightmap, SensorOptions
from engine.physics.template import (
    GRAVITY,
    JointType,
    ShapeKind,
    TemplateBuilder,
)
from physics_harness import ASSETS, Runner

LITTLEDOG = (
    ASSETS
    / "builtin"
    / "robotics"
    / "urdf"
    / "littledog"
    / "littledog.robot.json"
)


def test_link_poses_and_velocities_match_the_reference_kinematics():
    builder = TemplateBuilder()
    add_robot(builder, LITTLEDOG, position=(0.0, 0.0, 5.0))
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

    poses = runner.model.sensors.link_poses.to_numpy()
    velocities = runner.model.sensors.link_velocities.to_numpy()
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
    reading = resting.model.sensors.imu.to_numpy()[0, 0]
    np.testing.assert_allclose(
        reading[:3], mount.T @ (0.0, 0.0, GRAVITY), atol=1e-3
    )
    np.testing.assert_allclose(reading[3:], 0.0, atol=1e-6)

    falling = Runner(_box(10.0), dt=0.01, sensors=sensors)
    spin = np.array([0.3, -0.2, 0.5])
    falling.set_state(v=np.array([*spin, 0.0, 0.0, 0.0]))
    falling.run(3)
    reading = falling.model.sensors.imu.to_numpy()[0, 0]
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
        runner.model.sensors.heights.to_numpy()[0],
        slope * (0.6 + turned),
        atol=1e-10,
    )

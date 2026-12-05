"""The step's contact report: the touching points of the shapes that report, with forces that hold a resting body's
weight, and none of a shape that does not report or touches nothing."""

import numpy as np
import pytest
import vernon_dsl as vd
from engine.physics.bodies import Scene
from engine.physics.islands import ContactStep
from engine.physics.template import GRAVITY, ShapeKind

HALF = (0.1, 0.1, 0.1)
MASS = 2.0


def _box(scene, x, z):
    inertia = MASS / 3.0 * np.array([0.02, 0.02, 0.02])
    body = scene.spawn_body(0, mass=MASS, inertia=inertia, position=(x, 0.0, z))
    return scene.attach_shape(body, ShapeKind.BOX, HALF)


@pytest.mark.parametrize("real", [vd.f32, vd.f64])
def test_a_reporting_box_reports_the_points_that_hold_its_weight(real):
    scene = Scene(1, real=real, capacity=8, pair_capacity=16)
    plane = scene.attach_plane(0)
    resting = _box(scene, 0.0, HALF[2])
    quiet = _box(scene, 1.0, HALF[2])
    falling = _box(scene, -1.0, 5.0)
    scene.report_contacts(resting)
    scene.report_contacts(falling)
    scene.write_settings(0.01, 1)
    step = ContactStep.for_scene(scene, 1)
    arguments = scene.step_arguments()
    for _ in range(60):
        step(*arguments)

    pairs, values = scene.reported_contacts()
    rows = {
        name: scene.shapes.row(shape)
        for name, shape in (
            ("plane", plane),
            ("resting", resting),
            ("quiet", quiet),
            ("falling", falling),
        )
    }
    assert len(pairs) >= 4
    assert {frozenset(pair) for pair in pairs.tolist()} == {
        frozenset((rows["plane"], rows["resting"]))
    }
    # The force and normal are on A; turned onto the box, the points push it up and hold its weight.
    on_box = np.where(pairs[:, 0] == rows["resting"], 1.0, -1.0)[:, None]
    normals = values[:, 3:6] * on_box
    forces = values[:, 6:9] * on_box
    np.testing.assert_allclose(
        normals, np.tile([0.0, 0.0, 1.0], (len(pairs), 1)), atol=1e-5
    )
    np.testing.assert_allclose(values[:, 2], 0.0, atol=2e-3)
    weight = MASS * np.linalg.norm(GRAVITY)
    np.testing.assert_allclose(
        forces.sum(axis=0), [0.0, 0.0, weight], rtol=1e-2, atol=1e-2 * weight
    )

    scene.report_contacts(resting, False)
    step(*arguments)
    pairs, _ = scene.reported_contacts()
    assert len(pairs) == 0

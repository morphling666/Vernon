"""Articulations of any template as rows of a scene's cap classes: each row steps as its template's own cooked batch
does, a removed articulation's row takes the next one, and a template takes the smallest class with a free row."""

import numpy as np
import pytest
import vernon_dsl as vd
from engine.physics.bodies import Scene
from engine.physics.islands import ContactStep
from engine.physics.template import JointDynamics, JointType, TemplateBuilder
from physics_harness import Runner


def _chain(links: int, angle: float = 0.3):
    """A chain of bars hinged at the world about y, each turned `angle` from its parent, swinging with no contact."""
    builder = TemplateBuilder()
    parent = -1
    for index in range(links):
        parent = builder.add_link(
            f"bar{index}",
            parent,
            JointType.REVOLUTE,
            mass=1.0,
            inertia=(0.002, 0.004, 0.004),
            center=(0.05, 0.0, 0.0),
            axis=(0.0, 1.0, 0.0),
            position=(0.0, 0.0, 2.0) if parent < 0 else (0.1, 0.0, 0.0),
            dynamics=JointDynamics(damping=0.05),
            initial=(angle,),
        )
    return builder.build()


def _cooked(template, steps: int) -> np.ndarray:
    runner = Runner(template, dt=0.01)
    runner.run(steps)
    return np.concatenate([runner.q[0], runner.v[0]])


def _run(scene: Scene, steps: int) -> None:
    scene.write_settings(0.01, 1)
    step = ContactStep.for_scene(scene, 1)
    arguments = scene.step_arguments()
    for _ in range(steps):
        step(*arguments)


def test_rows_of_two_classes_step_as_their_templates_cooked_batches():
    small, large = _chain(5), _chain(20, angle=0.1)
    scene = Scene(
        2,
        capacity=32,
        pair_capacity=16,
        articulation_classes=((16, 2), (32, 1)),
    )
    first = scene.add_articulation(small, 1)
    second = scene.add_articulation(large, 0)
    assert scene.articulations.class_of(first.slot) == 0
    assert scene.articulations.class_of(second.slot) == 1
    _run(scene, 40)
    scene.validate(device=True)
    for handle, template in ((first, small), (second, large)):
        q, v = scene.articulation_state(handle)
        np.testing.assert_allclose(
            np.concatenate([q, v]), _cooked(template, 40), atol=1e-9
        )


def test_a_removed_articulations_row_takes_the_next_one():
    scene = Scene(
        1, capacity=16, pair_capacity=16, articulation_classes=((16, 1),)
    )
    first = scene.add_articulation(_chain(6), 0)
    _run(scene, 10)
    scene.remove_articulation(first)
    scene.validate(device=True)
    with pytest.raises(KeyError):
        scene.articulation_state(first)
    template = _chain(3, angle=-0.4)
    second = scene.add_articulation(template, 0)
    assert second.slot == first.slot
    assert scene.bodies.live == template.link_count
    _run(scene, 30)
    scene.validate(device=True)
    q, v = scene.articulation_state(second)
    np.testing.assert_allclose(
        np.concatenate([q, v]), _cooked(template, 30), atol=1e-9
    )


def test_a_template_takes_the_smallest_class_with_a_free_row():
    scene = Scene(1, real=vd.f32, articulation_classes=((16, 1), (32, 1)))
    rows = scene.articulations
    assert rows.class_of(scene.add_articulation(_chain(3), 0).slot) == 0
    assert rows.class_of(scene.add_articulation(_chain(3), 0).slot) == 1
    with pytest.raises(ValueError, match="no free row"):
        scene.add_articulation(_chain(3), 0)
    with pytest.raises(ValueError, match="at most 32 links and dofs"):
        scene.add_articulation(_chain(33), 0)
    scene.validate()

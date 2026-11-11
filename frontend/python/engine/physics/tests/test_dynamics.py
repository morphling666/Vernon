"""predict's mass matrix and free velocity, and the integration, against the numpy reference in f64."""

import numpy as np
import pytest
from engine.physics import reference
from engine.physics.template import (
    JOINT_DOF,
    JointDynamics,
    JointType,
    TemplateBuilder,
)
from physics_harness import Runner, unpack


def _random_rotation(rng) -> np.ndarray:
    q = rng.normal(size=4)
    return q / np.linalg.norm(q)


def _random_inertia(rng) -> np.ndarray:
    a = rng.normal(size=(3, 3))
    return a @ a.T + 0.05 * np.eye(3)


def _tree(seed: int):
    """A free base carrying a revolute arm, a ball joint and a prismatic slider on the arm, all off their axes."""
    rng = np.random.default_rng(seed)
    builder = TemplateBuilder()

    def link(name, parent, joint, **extra):
        placed = parent >= 0
        return builder.add_link(
            name,
            parent,
            joint,
            mass=rng.uniform(0.5, 2.0),
            inertia=_random_inertia(rng),
            center=rng.normal(scale=0.1, size=3),
            position=rng.normal(scale=0.3, size=3)
            if placed
            else (0.0, 0.0, 0.0),
            rotation=_random_rotation(rng) if placed else (1.0, 0.0, 0.0, 0.0),
            axis=rng.normal(size=3),
            **extra,
        )

    base = link("base", -1, JointType.FREE)
    arm = link(
        "arm",
        base,
        JointType.REVOLUTE,
        dynamics=JointDynamics(armature=0.1, damping=0.5),
    )
    link(
        "slider",
        arm,
        JointType.PRISMATIC,
        dynamics=JointDynamics(stiffness=3.0, springref=0.1),
    )
    link("ball", base, JointType.BALL, dynamics=JointDynamics(damping=0.2))
    return builder.build()


def _random_state(template, rng):
    q = template.rest_configuration()
    for index, link in enumerate(template.links):
        c = template.config_starts[index]
        if link.joint in (JointType.REVOLUTE, JointType.PRISMATIC):
            q[c] = rng.uniform(-1.0, 1.0)
        elif link.joint is JointType.BALL:
            q[c : c + 4] = _random_rotation(rng)
        elif link.joint is JointType.FREE:
            q[c : c + 4] = _random_rotation(rng)
            q[c + 4 : c + 7] = rng.normal(size=3)
    return q, rng.normal(size=template.dof_count)


def _free_velocity(template, q, v, h):
    kinematics = reference.forward_kinematics(template, q)
    mass = reference.mass_matrix(template, kinematics)
    force = -reference.bias_force(template, kinematics, v, template.gravity)
    for index, link in enumerate(template.links):
        d, c = template.dof_starts[index], template.config_starts[index]
        dynamics = link.dynamics
        for e in range(d, d + JOINT_DOF[link.joint]):
            mass[e, e] += dynamics.armature + h * dynamics.damping
            force[e] -= dynamics.damping * v[e]
        if link.joint in (JointType.REVOLUTE, JointType.PRISMATIC):
            force[d] -= dynamics.stiffness * (q[c] - dynamics.springref)
    return mass, v + h * np.linalg.solve(mass, force)


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_mass_matrix_and_free_velocity_match_reference(seed):
    template = _tree(seed)
    runner = Runner(template, worlds=2, dt=0.01)
    rng = np.random.default_rng(100 + seed)
    states = [_random_state(template, rng) for _ in range(2)]
    runner.set_state(
        q=np.stack([s[0] for s in states]), v=np.stack([s[1] for s in states])
    )
    runner.run()

    packed = runner.model.dynamics.mass.to_numpy()
    free = runner.model.dynamics.free.to_numpy()
    q_after, v_after = runner.q, runner.v
    for world, (q, v) in enumerate(states):
        mass, expected_free = _free_velocity(template, q, v, runner.h)
        np.testing.assert_allclose(
            unpack(packed[world], template.dof_count),
            mass,
            rtol=1e-10,
            atol=1e-10,
        )
        np.testing.assert_allclose(
            free[world], expected_free, rtol=1e-10, atol=1e-10
        )
        # No constraints, so the solve keeps the free velocity and integrates it.
        np.testing.assert_allclose(
            v_after[world], expected_free, rtol=1e-10, atol=1e-10
        )
        expected_q = reference.integrate(template, q, expected_free, runner.h)
        np.testing.assert_allclose(
            q_after[world], expected_q, rtol=1e-10, atol=1e-10
        )

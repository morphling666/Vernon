"""Pools of rows behind handles, and free bodies stepped from them."""

from __future__ import annotations

import numpy as np
import pytest
import vernon_dsl as vd
from engine.physics import reference
from engine.physics.bodies import STATIC, FreeMotion, Scene
from engine.physics.pools import Column, Pool
from engine.physics.template import (
    GRAVITY,
    JointType,
    ShapeKind,
    TemplateBuilder,
)


def _pool(capacity: int = 4) -> Pool:
    return Pool(
        {
            "value": Column(vd.f64, (3,), np.array([1.0, 2.0, 3.0])),
            "tag": Column(vd.i32),
        },
        capacity,
    )


def _values(pool: Pool, handle) -> np.ndarray:
    return pool.storages["value"].to_numpy()[pool.row(handle)]


def test_spawn_takes_the_lowest_free_row_and_fills_defaults():
    pool = _pool()
    a, b, c = (pool.spawn(0, tag=index) for index in range(3))
    assert [pool.row(h) for h in (a, b, c)] == [0, 1, 2]
    np.testing.assert_array_equal(_values(pool, a), [1.0, 2.0, 3.0])
    pool.despawn(b)
    pool.despawn(a)
    d = pool.spawn(1, value=[4.0, 5.0, 6.0])
    assert pool.row(d) == 0 and pool.world(d) == 1
    np.testing.assert_array_equal(_values(pool, d), [4.0, 5.0, 6.0])
    assert pool.storages["active"].to_numpy()[:3].tolist() == [1, 0, 1]
    pool.validate(device=True)


def test_a_despawned_handle_is_refused_even_when_its_slot_is_reused():
    pool = _pool()
    old = pool.spawn(0)
    pool.despawn(old)
    new = pool.spawn(0)
    assert new.slot == old.slot and new.generation == old.generation + 1
    with pytest.raises(KeyError):
        pool.row(old)
    with pytest.raises(KeyError):
        pool.despawn(old)
    assert pool.row(new) == 0


def test_growth_keeps_rows_on_the_device():
    pool = _pool(capacity=2)
    handles = pool.spawn_many(
        [0, 1, 0], tag=[7, 8, 9], value=np.arange(9.0).reshape(3, 3)
    )
    assert pool.capacity >= 3
    more = pool.spawn_many([1] * 10, tag=np.arange(10))
    assert pool.capacity >= 13
    tags = pool.storages["tag"].to_numpy()
    assert [tags[pool.row(h)] for h in handles] == [7, 8, 9]
    assert [tags[pool.row(h)] for h in more] == list(range(10))
    np.testing.assert_array_equal(_values(pool, handles[2]), [6.0, 7.0, 8.0])
    pool.validate(device=True)


def test_compaction_moves_rows_and_keeps_handles():
    pool = _pool(capacity=8)
    handles = pool.spawn_many(
        [0] * 6, tag=np.arange(6), value=np.arange(18.0).reshape(6, 3)
    )
    for index in (0, 2, 3):
        pool.despawn(handles[index])
    remap = pool.compact()
    assert pool.rows == pool.live == 3
    assert remap.tolist() == [-1, 1, -1, -1, 0, 2]
    tags = pool.storages["tag"].to_numpy()
    for index in (1, 4, 5):
        assert tags[pool.row(handles[index])] == index
        np.testing.assert_array_equal(
            _values(pool, handles[index]), np.arange(3.0) + 3 * index
        )
    assert pool.storages["active"].to_numpy()[:6].tolist() == [1, 1, 1, 0, 0, 0]
    pool.validate(device=True)


def test_random_operation_sequences_keep_the_invariants():
    rng = np.random.default_rng(3)
    pool = _pool(capacity=2)
    tags: dict = {}
    for step in range(120):
        roll = rng.random()
        live = pool.handles()
        if roll < 0.45 or not live:
            count = int(rng.integers(1, 4))
            values = rng.integers(0, 1000, count)
            for handle, tag in zip(
                pool.spawn_many(rng.integers(0, 3, count), tag=values),
                values,
                strict=True,
            ):
                tags[handle] = int(tag)
        elif roll < 0.8:
            handle = live[int(rng.integers(len(live)))]
            pool.despawn(handle)
            del tags[handle]
        elif roll < 0.9:
            handle = live[int(rng.integers(len(live)))]
            tags[handle] = int(rng.integers(1000))
            pool.write(handle, tag=tags[handle])
        else:
            pool.compact()
        pool.validate(device=step % 10 == 0)
    stored = pool.storages["tag"].to_numpy()
    assert {h: int(stored[pool.row(h)]) for h in pool.handles()} == tags


def _scene(worlds: int = 2) -> Scene:
    return Scene(worlds, capacity=2)


def test_scene_keeps_shape_body_rows_through_compaction():
    scene = _scene()
    bodies = [
        scene.spawn_body(index % 2, mass=1.0, inertia=[1.0, 1.0, 1.0])
        for index in range(5)
    ]
    shapes = [
        scene.attach_shape(body, ShapeKind.SPHERE, [0.1]) for body in bodies
    ]
    ground = scene.attach_shape(None, ShapeKind.BOX, [1.0, 1.0, 0.1], world=1)
    scene.despawn_body(bodies[0])
    scene.despawn_body(bodies[2])
    with pytest.raises(KeyError):
        scene.shapes.row(shapes[0])
    scene.compact()
    scene.validate(device=True)
    body_rows = scene.shapes.storages["body"].to_numpy()
    for body, shape in zip(bodies, shapes, strict=True):
        if body not in (bodies[0], bodies[2]):
            assert body_rows[scene.shapes.row(shape)] == scene.bodies.row(body)
    assert body_rows[scene.shapes.row(ground)] == STATIC
    assert scene.shapes.world(ground) == 1


def test_scene_refuses_malformed_objects():
    scene = _scene()
    with pytest.raises(ValueError):
        scene.spawn_body(0, mass=0.0, inertia=[1.0, 1.0, 1.0])
    with pytest.raises(ValueError):
        scene.spawn_body(2, mass=1.0, inertia=[1.0, 1.0, 1.0])
    with pytest.raises(ValueError):
        scene.spawn_body(0, mass=1.0, inertia=[1.0, -1.0, 1.0])
    body = scene.spawn_body(0, mass=1.0, inertia=[1.0, 1.0, 1.0])
    with pytest.raises(ValueError):
        scene.attach_shape(body, ShapeKind.BOX, [1.0])
    with pytest.raises(ValueError):
        scene.attach_shape(body, ShapeKind.SPHERE, [1.0], world=1)
    with pytest.raises(ValueError):
        scene.attach_shape(None, ShapeKind.SPHERE, [1.0])


def _step(scene: Scene, dt: float, substeps: int, frames: int = 1) -> None:
    scene.write_settings(dt, substeps)
    step = FreeMotion(scene.real, substeps)
    arguments = scene.arguments()
    for _ in range(frames):
        step(*arguments)


def test_free_fall_follows_the_explicit_step():
    scene = _scene()
    body = scene.spawn_body(
        1,
        mass=2.0,
        inertia=[0.1, 0.2, 0.3],
        position=[0.0, 0.0, 5.0],
        velocity=[1.0, 0.0, 0.0],
    )
    dt, frames = 0.01, 50
    _step(scene, dt, 1, frames)
    row = scene.bodies.row(body)
    q = scene.bodies.storages["q"].to_numpy()[row]
    v = scene.bodies.storages["v"].to_numpy()[row]
    # Semi-implicit Euler: z_n = z_0 - g h^2 n (n + 1) / 2.
    np.testing.assert_allclose(
        q[4:7],
        [dt * frames, 0.0, 5.0 - GRAVITY * dt * dt * frames * (frames + 1) / 2],
        atol=1e-12,
    )
    np.testing.assert_allclose(
        v, [0.0, 0.0, 0.0, 1.0, 0.0, -GRAVITY * dt * frames], atol=1e-12
    )
    np.testing.assert_array_equal(q[0:4], [1.0, 0.0, 0.0, 0.0])


def _random_body(rng):
    axes = np.linalg.qr(rng.normal(size=(3, 3)))[0]
    inertia = axes @ np.diag(rng.uniform(0.05, 0.5, 3)) @ axes.T
    rotation = rng.normal(size=4)
    return {
        "mass": float(rng.uniform(0.5, 3.0)),
        "inertia": inertia,
        "center": rng.uniform(-0.3, 0.3, 3),
        "position": rng.uniform(-1.0, 1.0, 3),
        "rotation": rotation / np.linalg.norm(rotation),
        "spin": rng.uniform(-3.0, 3.0, 3),
        "velocity": rng.uniform(-1.0, 1.0, 3),
    }


def test_a_pool_body_steps_as_a_free_joint_link():
    rng = np.random.default_rng(11)
    gravity = np.array([0.3, -0.2, -GRAVITY])
    torque, force = rng.normal(size=3), rng.normal(size=3)
    scene = Scene(1, gravity=gravity)
    spec = _random_body(rng)
    body = scene.spawn_body(0, **spec)
    scene.set_wrench(body, torque, force)
    h = 0.004
    _step(scene, h, 1)

    builder = TemplateBuilder()
    builder.add_link(
        "body",
        -1,
        JointType.FREE,
        mass=spec["mass"],
        inertia=spec["inertia"],
        center=spec["center"],
    )
    template = builder.build(gravity=gravity)
    q = np.concatenate([spec["rotation"], spec["position"]])
    v = np.concatenate([spec["spin"], spec["velocity"]])
    kinematics = reference.forward_kinematics(template, q)
    center = reference.quaternion_matrix(spec["rotation"]) @ spec["center"]
    # The wrench at the center as a generalized force on (spin, origin velocity).
    generalized = np.concatenate([torque + np.cross(center, force), force])
    rates = np.linalg.solve(
        reference.mass_matrix(template, kinematics),
        generalized - reference.bias_force(template, kinematics, v, gravity),
    )
    expected_v = v + h * rates
    expected_q = reference.integrate(template, q, expected_v, h)
    row = scene.bodies.row(body)
    np.testing.assert_allclose(
        scene.bodies.storages["v"].to_numpy()[row],
        expected_v,
        rtol=0,
        atol=1e-12,
    )
    np.testing.assert_allclose(
        scene.bodies.storages["q"].to_numpy()[row],
        expected_q,
        rtol=0,
        atol=1e-12,
    )


def test_a_body_steps_the_same_in_any_row_and_inactive_rows_stay():
    rng = np.random.default_rng(5)
    spec = _random_body(rng)
    alone = Scene(1)
    single = alone.spawn_body(0, **spec)
    _step(alone, 0.01, 2, 3)

    crowd = Scene(3)
    others = [
        crowd.spawn_body(int(w), **_random_body(rng))
        for w in rng.integers(0, 3, 70)
    ]
    target = crowd.spawn_body(2, **spec)
    crowd.despawn_body(others[5])
    hole = crowd.bodies.storages["q"].to_numpy()[5].copy()
    _step(crowd, 0.01, 2, 3)

    q = crowd.bodies.storages["q"].to_numpy()
    np.testing.assert_array_equal(
        q[crowd.bodies.row(target)],
        alone.bodies.storages["q"].to_numpy()[alone.bodies.row(single)],
    )
    np.testing.assert_array_equal(q[5], hole)

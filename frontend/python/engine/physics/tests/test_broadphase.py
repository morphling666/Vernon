"""Candidate pairs from the pools, against every pair tested on the host."""

from __future__ import annotations

import numpy as np
import pytest
from engine.physics import reference
from engine.physics.bodies import Scene
from engine.physics.broadphase import (
    ALL_PAIRS_LIMIT,
    BroadPhase,
    build_static_tree,
    static_boxes,
    validate_static_tree,
)
from engine.physics.template import JointType, ShapeKind, TemplateBuilder

DT = 0.01
SUBSTEPS = 2


def _random_shape(scene: Scene, rng, body, world: int, spread: float):
    kind = ShapeKind(int(rng.integers(4)))
    size = {
        ShapeKind.SPHERE: [rng.uniform(0.05, 0.3)],
        ShapeKind.CAPSULE: rng.uniform(0.05, 0.3, 2),
        ShapeKind.CYLINDER: rng.uniform(0.05, 0.3, 2),
        ShapeKind.BOX: rng.uniform(0.05, 0.3, 3),
    }[kind]
    group = int(rng.choice([1, 2, 3]))
    mask = int(rng.choice([-1, -1, 1, 2]))
    position = (
        rng.uniform(-spread, spread, 3)
        if body is None
        else rng.uniform(-0.2, 0.2, 3)
    )
    return scene.attach_shape(
        body,
        kind,
        size,
        world=world,
        position=position,
        rotation=rng.normal(size=4),
        group=group,
        mask=mask,
    )


def _populate(scene: Scene, rng, per_world, statics: int, spread: float):
    """Bodies of one to three shapes, so some pairs share a body, plus static shapes; then some despawns."""
    bodies = []
    for world, count in enumerate(per_world):
        shapes = 0
        while shapes < count:
            body = scene.spawn_body(
                world,
                mass=1.0,
                inertia=[0.1, 0.1, 0.1],
                position=rng.uniform(-spread, spread, 3),
                rotation=rng.normal(size=4),
                spin=rng.uniform(-5.0, 5.0, 3),
                velocity=rng.uniform(-2.0, 2.0, 3),
            )
            bodies.append(body)
            for _ in range(min(int(rng.integers(1, 4)), count - shapes)):
                _random_shape(scene, rng, body, world, spread)
                shapes += 1
        for _ in range(statics):
            _random_shape(scene, rng, None, world, spread)
    for body in bodies[:: max(len(bodies) // 5, 1)][1:]:
        scene.despawn_body(body)


def _run(scene: Scene, hierarchy=None):
    scene.write_settings(DT, SUBSTEPS)
    phase = scene.broadphase(hierarchy)
    phase(*scene.broadphase_arguments())
    return scene.candidate_pairs()


def _expected(scene: Scene) -> set:
    """Every pair of live shapes in one world, not both static and not on one body, whose filters admit each other
    and whose device boxes overlap."""
    bounds = scene.bounds.to_numpy().astype(np.float64)
    storages = {
        name: storage.to_numpy()
        for name, storage in scene.shapes.storages.items()
    }
    rows = np.array(
        [scene.shapes.row(shape) for shape in scene.shapes.handles()]
    )
    body, world, groups = (
        storages["body"][rows],
        storages["world"][rows],
        storages["filter"][rows],
    )
    a, b = np.triu_indices(rows.size, 1)
    boxes = bounds[rows]
    keep = (
        (world[a] == world[b])
        & ((body[a] >= 0) | (body[b] >= 0))
        & (body[a] != body[b])
    )
    keep &= ((groups[a, 0] & groups[b, 1]) != 0) & (
        (groups[b, 0] & groups[a, 1]) != 0
    )
    keep &= np.all(boxes[a, 0:3] <= boxes[b, 3:6], axis=1) & np.all(
        boxes[b, 0:3] <= boxes[a, 3:6], axis=1
    )
    return {
        frozenset((int(rows[i]), int(rows[j])))
        for i, j in zip(a[keep], b[keep], strict=True)
    }


def _check(scene: Scene, pairs: np.ndarray) -> None:
    found = [frozenset(map(int, pair)) for pair in pairs]
    assert len(found) == len(set(found)), "a pair is reported twice"
    assert set(found) == _expected(scene)
    body = scene.shapes.storages["body"].to_numpy()
    assert np.all(body[pairs[:, 0]] >= 0), "a pair's first shape is static"
    counts = scene.pairs.counts.to_numpy()
    assert counts[0] == counts[1] == len(pairs)


def test_static_trees_hold_their_shapes():
    rng = np.random.default_rng(1)
    count = 60
    geometry = np.zeros((count, 10))
    geometry[:, 0:3] = rng.uniform(0.1, 1.0, (count, 3))
    geometry[:, 3:6] = rng.uniform(-10.0, 10.0, (count, 3))
    quaternions = rng.normal(size=(count, 4))
    geometry[:, 6:10] = quaternions / np.linalg.norm(
        quaternions, axis=1, keepdims=True
    )
    kinds = rng.integers(0, 4, count)
    boxes = static_boxes(kinds, geometry)
    rows = rng.permutation(200)[:count]
    worlds = rng.integers(0, 4, count)
    worlds[worlds == 2] = 3
    bounds, links, roots = build_static_tree(boxes, rows, worlds, 5)
    validate_static_tree(bounds, links, roots, rows, boxes)
    assert roots[2, 0] == roots[2, 1] and roots[4, 0] == roots[4, 1]
    again = build_static_tree(boxes, rows, worlds, 5)
    for left, right in zip((bounds, links, roots), again, strict=True):
        np.testing.assert_array_equal(left, right)


def test_bounds_hold_the_shape_over_the_frame():
    rng = np.random.default_rng(2)
    scene = Scene(1, capacity=8)
    shapes, bodies = [], []
    for kind, size in (
        (ShapeKind.SPHERE, [0.2]),
        (ShapeKind.CAPSULE, [0.1, 0.3]),
        (ShapeKind.BOX, [0.1, 0.2, 0.3]),
    ):
        body = scene.spawn_body(
            0,
            mass=1.0,
            inertia=[0.1, 0.1, 0.1],
            rotation=rng.normal(size=4),
            spin=rng.uniform(-20.0, 20.0, 3),
            velocity=rng.uniform(-5.0, 5.0, 3),
        )
        bodies.append(body)
        shapes.append(
            scene.attach_shape(
                body,
                kind,
                size,
                position=[0.3, -0.1, 0.2],
                rotation=rng.normal(size=4),
            )
        )
    _run(scene)
    bounds = scene.bounds.to_numpy()
    q, v = (
        scene.bodies.storages["q"].to_numpy(),
        scene.bodies.storages["v"].to_numpy(),
    )
    geometry = scene.shapes.storages["geometry"].to_numpy()
    directions = rng.normal(size=(400, 3))
    directions /= np.linalg.norm(directions, axis=1, keepdims=True)
    for body, shape, kind in zip(
        bodies,
        shapes,
        (ShapeKind.SPHERE, ShapeKind.CAPSULE, ShapeKind.BOX),
        strict=True,
    ):
        b, s = scene.bodies.row(body), scene.shapes.row(shape)
        size, local = (
            geometry[s, 0:3],
            reference.quaternion_matrix(geometry[s, 6:10]),
        )
        if kind is ShapeKind.SPHERE:
            points = directions * size[0]
        elif kind is ShapeKind.CAPSULE:
            points = directions * size[0] + np.outer(
                np.sign(directions[:, 2]), [0.0, 0.0, size[1]]
            )
        else:
            points = np.sign(directions) * size
        points = points @ local.T + geometry[s, 3:6]
        for t in np.linspace(0.0, DT, 5):
            spin = np.concatenate([[0.0], v[b, 0:3]])
            turned = q[b, 0:4] + 0.5 * t * reference.quaternion_product(
                spin, q[b, 0:4]
            )
            rotation = reference.quaternion_matrix(
                turned / np.linalg.norm(turned)
            )
            world = points @ rotation.T + q[b, 4:7] + t * v[b, 3:6]
            assert np.all(world >= bounds[s, 0:3]) and np.all(
                world <= bounds[s, 3:6]
            )


@pytest.mark.parametrize("statics", [0, 6])
def test_small_worlds_test_every_pair(statics):
    rng = np.random.default_rng(3 + statics)
    scene = Scene(3, capacity=16, pair_capacity=1024)
    _populate(scene, rng, [40, 0, 25], statics, 1.0)
    pairs = _run(scene)
    assert len(pairs) > 20
    _check(scene, pairs)
    np.testing.assert_array_equal(_run(scene), pairs)


def test_a_large_world_builds_a_hierarchy_that_finds_the_same_pairs():
    rng = np.random.default_rng(4)
    scene = Scene(3, capacity=64, pair_capacity=4096)
    _populate(
        scene, rng, [ALL_PAIRS_LIMIT * 3, 30, ALL_PAIRS_LIMIT + 20], 5, 2.5
    )
    # A clump at one point gives many equal Morton codes, which the position breaks.
    for _ in range(20):
        body = scene.spawn_body(
            0, mass=1.0, inertia=[0.1, 0.1, 0.1], position=[1.0, 1.0, 1.0]
        )
        scene.attach_shape(body, ShapeKind.SPHERE, [0.05])
    assert np.any(scene.dynamic_shape_counts() > ALL_PAIRS_LIMIT)
    tree_pairs = _run(scene)
    assert len(tree_pairs) > 100
    _check(scene, tree_pairs)
    np.testing.assert_array_equal(_run(scene, hierarchy=True), tree_pairs)
    # The CPU tiers' serial broadphase: its refit, one lane per world, finishes the same nodes in the same rounds, and
    # its sorts order the same.
    serial = BroadPhase(
        scene.real,
        scene.shapes.capacity,
        scene.pair_capacity,
        scene.worlds,
        hierarchy=True,
        serial=True,
    )
    serial(*scene.broadphase_arguments())
    np.testing.assert_array_equal(scene.candidate_pairs(), tree_pairs)
    every_pair = _run(scene, hierarchy=False)
    assert {frozenset(map(int, p)) for p in every_pair} == {
        frozenset(map(int, p)) for p in tree_pairs
    }


def test_an_overflow_keeps_a_prefix_and_reports_the_count():
    rng = np.random.default_rng(5)
    scene = Scene(2, capacity=16, pair_capacity=4096)
    _populate(scene, rng, [50, 50], 4, 0.8)
    full = _run(scene)
    assert len(full) > 40
    scene.pairs = scene._pair_buffer(16)
    clipped = _run(scene)
    assert scene.pairs.counts.to_numpy().tolist() == [16, len(full)]
    np.testing.assert_array_equal(clipped, full[:16])
    assert scene.grow_pairs() and scene.pair_capacity >= len(full)
    np.testing.assert_array_equal(_run(scene), full)
    assert not scene.grow_pairs()


def _chain():
    """Three links hinged in a column, each a sphere overlapping both others."""
    builder = TemplateBuilder()
    parent = -1
    for index in range(3):
        parent = builder.add_link(
            f"link{index}",
            parent,
            JointType.FREE if parent < 0 else JointType.REVOLUTE,
            mass=1.0,
            inertia=(0.01, 0.01, 0.01),
            position=(0.0, 0.0, 0.0) if parent < 0 else (0.0, 0.0, 0.05),
            initial=(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0) if parent < 0 else None,
        )
        builder.add_shape(parent, ShapeKind.SPHERE, [0.1])
    return builder.build()


@pytest.mark.parametrize("self_collision", [False, True])
def test_an_articulations_links_meet_other_articulations_and_each_other_only_past_their_parents(
    self_collision,
):
    scene = Scene(
        1, capacity=16, pair_capacity=64, articulation_classes=((16, 2),)
    )
    template = _chain()
    first = scene.add_articulation(template, 0, self_collision=self_collision)
    scene.add_articulation(template, 0)
    links = {
        scene.bodies.row(body): (robot, link)
        for robot, row in enumerate(sorted(scene._links))
        for link, body in enumerate(scene._links[row])
    }
    body = scene.shapes.storages["body"].to_numpy()
    found = {
        frozenset(links[int(body[shape])] for shape in pair)
        for pair in _run(scene)
    }
    first_row = scene.articulations.row(first)
    robot = sorted(scene._links).index(first_row)
    own = {pair for pair in found if all(r == robot for r, _ in pair)}
    # Only the first robot's root and its grandchild, which no joint joins, meet within one robot.
    assert own == (
        {frozenset({(robot, 0), (robot, 2)})} if self_collision else set()
    )
    other = 1 - robot
    assert not any(all(r == other for r, _ in pair) for pair in found)
    # Every link of one robot meets every link of the other, which overlap at the same place.
    across = {pair for pair in found if {r for r, _ in pair} == {0, 1}}
    assert len(across) == 9


def test_pairs_follow_spawns_despawns_and_compaction():
    rng = np.random.default_rng(6)
    scene = Scene(2, capacity=8, pair_capacity=2048)
    _populate(scene, rng, [30, 30], 3, 0.8)
    _check(scene, _run(scene))
    for shape in scene.shapes.handles()[::4]:
        scene.despawn_shape(shape)
    _check(scene, _run(scene))
    scene.compact()
    scene.validate(device=True)
    _check(scene, _run(scene))
    _populate(scene, rng, [10, 10], 2, 0.8)
    _check(scene, _run(scene))

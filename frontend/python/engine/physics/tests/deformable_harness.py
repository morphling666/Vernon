"""Deformables for tests: meshes derived by the engine's cook (`libvcore.deformables`), spawned into one world of a
pool fitted to them (deformable_pool.py)."""

from __future__ import annotations

from typing import Sequence

import numpy as np
import vernon_dsl as vd
from engine import libvcore
from engine.physics.deformable_contact import ColliderCapacity, ColliderMesh
from engine.physics.deformable_pool import (
    DeformableBlock,
    DeformableMaterial,
    DeformablePool,
    DeformableSpawn,
    Hold,
    fitting_tier,
)
from engine.physics.ground import Plane
from engine.physics.template import GRAVITY
from engine.physics.vbd import VbdOptions

cook = libvcore.deformables
NO_GRAVITY = (0.0, 0.0, 0.0)
DOWN = (0.0, 0.0, -GRAVITY)


def grid_cloth(
    size, cells, origin=(0.0, 0.0, 0.0)
) -> tuple[np.ndarray, np.ndarray]:
    """A sheet's particles and triangles in the xy plane, `(cells[0] + 1) (cells[1] + 1)` particles x-major."""
    sheet = cook.grid_sheet(size=size, cells=cells, origin=origin, axes=[0, 1])
    return sheet["positions"], sheet["triangles"]


def grid_solid(
    size, cells, origin=(0.0, 0.0, 0.0)
) -> tuple[np.ndarray, np.ndarray]:
    mesh = cook.box_tets(size, cells, origin)
    return mesh["positions"], mesh["tets"]


def joined(
    *meshes: tuple[np.ndarray, np.ndarray],
) -> tuple[np.ndarray, np.ndarray]:
    """Meshes as one mesh of disjoint parts, each part's particles after the previous part's."""
    positions, elements, first = [], [], 0
    for points, cells in meshes:
        positions.append(points)
        elements.append(np.asarray(cells) + first)
        first += points.shape[0]
    return np.concatenate(positions), np.concatenate(elements)


def _holds(pinned, holds) -> tuple:
    pinned = np.asarray(pinned, dtype=np.int64).reshape(-1)
    return ((Hold(pinned),) if pinned.size else ()) + tuple(holds)


def cloth(
    positions, triangles, material=None, pinned=(), holds=(), **kw
) -> DeformableSpawn:
    rest = np.asarray(positions, dtype=np.float64)
    return DeformableSpawn(
        cook.derive_cloth(rest, np.asarray(triangles, dtype=np.int64)),
        rest,
        material or DeformableMaterial.cloth(),
        holds=_holds(pinned, holds),
        **kw,
    )


def solid(
    positions, tets, material=None, pinned=(), holds=(), **kw
) -> DeformableSpawn:
    rest = np.asarray(positions, dtype=np.float64)
    return DeformableSpawn(
        cook.derive_solid(rest, np.asarray(tets, dtype=np.int64)),
        rest,
        material or DeformableMaterial.solid(),
        holds=_holds(pinned, holds),
        **kw,
    )


def rod(
    positions, material=None, pinned=(), holds=(), offsets=None, **kw
) -> DeformableSpawn:
    """A rod through `positions`, one strand unless `offsets` splits them."""
    rest = np.asarray(positions, dtype=np.float64)
    offsets = [0, rest.shape[0]] if offsets is None else offsets
    return DeformableSpawn(
        cook.derive_rod(rest, np.asarray(offsets, dtype=np.int64)),
        rest,
        material or DeformableMaterial.rod(),
        holds=_holds(pinned, holds),
        **kw,
    )


def pairs(points, material=None, **kw) -> DeformableSpawn:
    """Loose points as two-point strands, each a spring, for an even count of points."""
    points = np.asarray(points, dtype=np.float64)
    if points.shape[0] % 2:
        raise ValueError("pairs takes an even count of points")
    return rod(
        points, material, offsets=np.arange(0, points.shape[0] + 1, 2), **kw
    )


def pool_for(
    spawns: Sequence[DeformableSpawn],
    real=vd.f64,
    options: VbdOptions | None = None,
    colliders: Sequence[ColliderMesh] = (),
    bodies: Sequence[Sequence[int]] = (),
    capacity: ColliderCapacity | None = None,
    gravity=DOWN,
    ground: Plane | None = None,
) -> DeformablePool:
    """A one-world pool fitted to `spawns` with `colliders` and their responding `bodies` set, before any spawn."""
    capacity = capacity or ColliderCapacity.fitting(colliders, bodies)
    pool = DeformablePool(
        fitting_tier(spawns, colliders=capacity), real, options
    )
    pool.set_world(0, gravity, ground)
    if colliders:
        pool.set_colliders(0, colliders, bodies)
    return pool


def spawn_all(
    pool: DeformablePool, spawns: Sequence[DeformableSpawn]
) -> list[DeformableBlock]:
    handles = [pool.spawn(0, s) for s in spawns]
    pool.validate()
    return handles


def spawned(
    spawns: Sequence[DeformableSpawn] | DeformableSpawn, **kw
) -> tuple[DeformablePool, list[DeformableBlock]]:
    """`pool_for` then `spawn_all`, for spawns held by no collider posed off the identity."""
    spawns = [spawns] if isinstance(spawns, DeformableSpawn) else list(spawns)
    pool = pool_for(spawns, **kw)
    return pool, spawn_all(pool, spawns)


def masses(pool: DeformablePool, handle: DeformableBlock) -> np.ndarray:
    inverse = pool.inverse_masses(handle)
    return np.divide(
        1.0, inverse, out=np.zeros_like(inverse), where=inverse > 0.0
    )

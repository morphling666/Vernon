"""Seeded value noise lattices shared by the terrain bake's layer weights and
heights (ground_kernels.py interpolates them)."""

from __future__ import annotations

import numpy as np


def mix64(state: np.ndarray) -> np.ndarray:
    """SplitMix64's finalizer over uint64 arrays."""
    state = (state ^ (state >> np.uint64(30))) * np.uint64(0xBF58476D1CE4E5B9)
    state = (state ^ (state >> np.uint64(27))) * np.uint64(0x94D049BB133111EB)
    return state ^ (state >> np.uint64(31))


def smoothstep(edge0: float, edge1: float, x: np.ndarray) -> np.ndarray:
    t = np.clip((x - edge0) / (edge1 - edge0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def lattice_values(seed: int, ix: np.ndarray, iy: np.ndarray) -> np.ndarray:
    """The value in [0, 1) of a value noise's lattice points (`ix`, `iy`)."""
    with np.errstate(over="ignore"):
        key = ix.astype(np.int64).view(np.uint64) ^ (
            iy.astype(np.int64).view(np.uint64) << np.uint64(32)
        )
        hashed = mix64(np.uint64(seed) ^ mix64(key))
    return (hashed >> np.uint64(11)).astype(np.float64) * 2.0**-53


def face_meters(
    leaf_u: int,
    leaf_v: int,
    lod_num: int,
    resolution_power: int,
    radius_m: float,
) -> tuple[np.ndarray, np.ndarray]:
    """A leaf's cell centers in meters along its cube face, u fastest, as
    layer weight columns run. A finest cell's side is taken at the face's
    center, where the face's [-1, 1] spans 2 radii."""
    return grid_meters(
        leaf_u, leaf_v, lod_num, resolution_power, 2.0 * radius_m
    )


def grid_meters(
    leaf_u: int,
    leaf_v: int,
    lod_num: int,
    resolution_power: int,
    span_m: float,
) -> tuple[np.ndarray, np.ndarray]:
    """A leaf's cell centers in meters from the corner of a square chart
    `span_m` across, u fastest, as layer weight columns run."""
    resolution = 1 << resolution_power
    max_lod = lod_num - 1 + resolution_power
    cell_m = span_m / float(1 << max_lod)
    cells = np.arange(resolution, dtype=np.float64) + 0.5
    uu, vv = np.meshgrid(
        (leaf_u * resolution + cells) * cell_m,
        (leaf_v * resolution + cells) * cell_m,
        indexing="xy",
    )
    return uu.ravel(), vv.ravel()

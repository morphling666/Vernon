"""Soft solids promoted into the pools' Newton-SAP islands (architecture.md 7.4): a tet mesh's vertices are particles
of the body pool, its tets elements over their rows, solved with their contacts by the islands' conjugate gradients
(`islands.solve_island_iterations`).

A solid's tets join its particles into one island (`islands.hook_elements`), and every island holding a tet takes the
iterative class. The surface vertices carry spheres for contact; the spheres are in `SOLID_GROUP` alone and their
masks exclude it, so solids touch neither each other nor themselves.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import vernon_dsl as vd

from .deformable_pool import DeformableBlock, DeformablePool
from .elements import TET_FIELDS
from .pools import Handle
from .spatial import REAL
from .vbd import TETS

SOLID_GROUP = 1 << 29
# `SolidElements.indices`: the tets, then where their corners start, then the per-row incidence offsets.
SOLID_HEAD = 2


@vd.params
class SolidElements:
    # The tet count, then the start of the corners; from `SOLID_HEAD`, per body row the start of its incident entries
    # and, past the last row, their end, all as positions in `indices`; the incident entries `4 tet + corner` by
    # body row; then each tet's four corners' body rows.
    indices: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    # Per tet its record (`elements.TET_*`).
    records: vd.TensorView[REAL, (vd.dyn, TET_FIELDS), vd.read]


@vd.func
def incident_elements(solids, body):
    """The positions in `indices` of a body row's incident `4 tet + corner` entries."""
    return solids.indices[SOLID_HEAD + body], solids.indices[
        SOLID_HEAD + body + 1
    ]


@vd.func
def element_corner(solids, e, k):
    return solids.indices[solids.indices[1] + 4 * e + k]


@dataclass(frozen=True)
class Solid:
    """A promoted solid: its particles by its deformable's particle, and its tets over them with their records."""

    particles: tuple[Handle, ...]
    tets: np.ndarray
    records: np.ndarray


def check_promotable(pool: DeformablePool, handle: DeformableBlock) -> None:
    if (
        any(count for kind, (_, count) in handle.kinds.items() if kind != TETS)
        or not handle.kinds[TETS][1]
    ):
        raise ValueError("a promoted solid holds tets and no other elements")
    carried = pool.carriers.collider.to_numpy()[handle.particles]
    if (
        np.any(pool.pinned(handle))
        or np.any(carried >= 0)
        or handle.rows["attachments"][1]
    ):
        raise ValueError(
            "a promoted solid has no held vertices; attach it with a joint instead"
        )
    if np.any(pool.inverse_masses(handle) <= 0.0):
        raise ValueError("every vertex of a promoted solid is in a tet")


def surface_vertices(tets: np.ndarray) -> np.ndarray:
    """The vertices on a tet face that no other tet shares."""
    tets = np.asarray(tets, dtype=np.int64)
    sides = np.sort(
        np.concatenate(
            [
                tets[:, [1, 2, 3]],
                tets[:, [0, 3, 2]],
                tets[:, [0, 1, 3]],
                tets[:, [0, 2, 1]],
            ]
        ),
        1,
    )
    faces, counts = np.unique(sides, axis=0, return_counts=True)
    return np.unique(faces[counts == 1])


def solid_table(
    real, capacity: int, corners: np.ndarray, records: np.ndarray
) -> SolidElements:
    """The device table of tets with `corners` (body rows) and `records` over a body pool of `capacity` rows."""
    dtype = {vd.f64: np.float64, vd.f32: np.float32}[real]
    corners = np.asarray(corners, dtype=np.int64).reshape(-1, 4)
    flat = corners.reshape(-1)
    order = np.argsort(flat, kind="stable")
    incidence = SOLID_HEAD + capacity + 1
    offsets = incidence + np.searchsorted(flat[order], np.arange(capacity + 1))
    indices = np.concatenate(
        [[corners.shape[0], incidence + flat.size], offsets, order, flat]
    )
    rows = np.asarray(records, dtype=np.float64).reshape(-1, TET_FIELDS)
    if rows.shape[0] == 0:
        rows = np.zeros((1, TET_FIELDS))
    return SolidElements(
        indices=vd.storage.from_numpy(indices.astype(np.int32)),
        records=vd.storage.from_numpy(np.ascontiguousarray(rows, dtype=dtype)),
    )

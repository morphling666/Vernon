"""Occupancy: the footprints placement has claimed, as a value stages pass on.

A stage opens the occupancy it is given (`open`), claims footprints into the
`Claims` while it places, and closes them into the occupancy it returns. So
what a stage keeps clear of is its input, and stage order is the data flow in
`Placement.forward`, not side effects on a shared index.

`open` hands the native index over instead of copying it, so the occupancy it
was called on is spent: reading or opening it again raises. `copy` branches.
"""

from __future__ import annotations

from collections.abc import Iterable, Sequence
from typing import TYPE_CHECKING

import numpy as np

from engine.location.placement.models import MeshFootprint
from engine.placement_index import FootprintIndex

if TYPE_CHECKING:
    from engine.location.placement.region_map import RegionMap

Bounds = tuple[np.ndarray, np.ndarray]


def _native(footprint: MeshFootprint) -> tuple:
    box = footprint.box_size
    return (
        float(footprint.center[0]),
        float(footprint.center[1]),
        float(footprint.radius),
        float(footprint.yaw),
        None if box is None else (float(box[0]), float(box[1])),
    )


class _Footprints:
    """Footprints in claim order over a native index (footprint_index.h),
    which finds the ones a candidate overlaps (`footprints_overlap`)."""

    def __init__(
        self,
        bounds: Bounds | None,
        grid_size: int,
        index: FootprintIndex | None = None,
        footprints: list[MeshFootprint] | None = None,
    ):
        self.bounds = bounds
        self.grid_size = grid_size
        if index is None:
            lo, hi = (None, None) if bounds is None else bounds
            index = FootprintIndex.build(
                None if lo is None else (float(lo[0]), float(lo[1])),
                None if hi is None else (float(hi[0]), float(hi[1])),
                grid_size,
            )
        self._index: FootprintIndex | None = index
        self._footprints: list[MeshFootprint] | None = footprints or []

    def _live(self) -> tuple[FootprintIndex, list[MeshFootprint]]:
        if self._index is None:
            raise RuntimeError(
                f"{type(self).__name__} was handed on; read the one it "
                "became, or copy it before opening"
            )
        return self._index, self._footprints

    def _hand_over(self) -> tuple[FootprintIndex, list[MeshFootprint]]:
        index, footprints = self._live()
        self._index, self._footprints = None, None
        return index, footprints

    @property
    def count(self) -> int:
        return len(self._live()[1])

    @property
    def footprints(self) -> Sequence[MeshFootprint]:
        return tuple(self._live()[1])

    def overlaps(self, footprint: MeshFootprint) -> bool:
        return self._live()[0].overlaps(*_native(footprint))

    def overlapping(self, footprint: MeshFootprint) -> list[MeshFootprint]:
        """The claimed footprints `footprint` overlaps, in claim order."""
        index, footprints = self._live()
        return [footprints[i] for i in index.overlapping(*_native(footprint))]

    def validate(self) -> None:
        index, footprints = self._live()
        if len(index) != len(footprints):
            raise AssertionError("footprint index count does not match records")
        index.validate()


class Occupancy(_Footprints):
    """Claimed footprints, read-only; `open` claims more."""

    @classmethod
    def empty(cls, bounds: Bounds | None = None, grid_size: int = 32):
        return cls(bounds, grid_size)

    def open(self, budget: int | None = None) -> Claims:
        """Claims over this occupancy, which they take over, placing at most
        `budget` meshes (unbounded when None)."""
        index, footprints = self._hand_over()
        return Claims(self.bounds, self.grid_size, index, footprints, budget)

    def claimed(self, footprints: Iterable[MeshFootprint]) -> Occupancy:
        """This occupancy, spent, with `footprints` claimed after its own."""
        claims = self.open()
        for footprint in footprints:
            claims.reserve(footprint)
        return claims.close()

    def copy(self) -> Occupancy:
        return Occupancy.empty(self.bounds, self.grid_size).claimed(
            self.footprints
        )

    def __fingerprint__(self):
        return (self.bounds, self.grid_size, self.footprints)

    def save(self, path) -> None:
        if self.bounds is None:
            raise ValueError("only a bounded occupancy can be saved")
        footprints = self._live()[1]
        n = len(footprints)
        box_sizes = np.zeros((n, 2), dtype=np.float64)
        has_box = np.zeros((n,), dtype=bool)
        for idx, footprint in enumerate(footprints):
            if footprint.box_size is not None:
                box_sizes[idx] = footprint.box_size
                has_box[idx] = True
        np.savez_compressed(
            path,
            version=np.array([1], dtype=np.int32),
            grid_size=np.array([self.grid_size], dtype=np.int32),
            bounds_min=np.asarray(self.bounds[0], dtype=np.float64),
            bounds_max=np.asarray(self.bounds[1], dtype=np.float64),
            centers=np.array(
                [f.center for f in footprints], dtype=np.float64
            ).reshape(n, 2),
            radii=np.array([f.radius for f in footprints], dtype=np.float64),
            yaws=np.array([f.yaw for f in footprints], dtype=np.float64),
            box_sizes=box_sizes,
            has_box=has_box,
            labels=np.asarray([f.label for f in footprints], dtype=np.str_),
        )

    @classmethod
    def load(cls, path) -> Occupancy:
        with np.load(path, allow_pickle=False) as data:
            version = int(data["version"][0])
            if version != 1:
                raise ValueError(
                    f"unsupported footprint cache version: {version}"
                )
            bounds = (
                np.asarray(data["bounds_min"], dtype=np.float64),
                np.asarray(data["bounds_max"], dtype=np.float64),
            )
            centers = np.asarray(data["centers"], dtype=np.float64)
            radii = np.asarray(data["radii"], dtype=np.float64)
            yaws = np.asarray(data["yaws"], dtype=np.float64)
            box_sizes = np.asarray(data["box_sizes"], dtype=np.float64)
            has_box = np.asarray(data["has_box"], dtype=bool)
            occupancy = cls.empty(bounds, int(data["grid_size"][0])).claimed(
                MeshFootprint(
                    label=str(label),
                    center=centers[idx].copy(),
                    radius=float(radii[idx]),
                    yaw=float(yaws[idx]),
                    box_size=box_sizes[idx].copy() if has_box[idx] else None,
                )
                for idx, label in enumerate(np.asarray(data["labels"]))
            )
        occupancy.validate()
        return occupancy


class Claims(_Footprints):
    """One stage's writes into an occupancy. `place` claims a placed mesh's
    footprint and counts against the budget; `reserve` claims space no mesh
    of the stage stands on (a house's garden), uncounted. A mesh counts when
    it claims, so a stage never places past its budget and leaves no claim
    behind for a mesh it dropped."""

    def __init__(
        self,
        bounds: Bounds | None,
        grid_size: int,
        index: FootprintIndex,
        footprints: list[MeshFootprint],
        budget: int | None,
    ):
        super().__init__(bounds, grid_size, index, footprints)
        self.budget = None if budget is None else max(int(budget), 0)
        self.placed = 0

    @property
    def remaining(self) -> int | None:
        return None if self.budget is None else self.budget - self.placed

    @property
    def full(self) -> bool:
        return self.budget is not None and self.placed >= self.budget

    def place(self, footprint: MeshFootprint) -> bool:
        """Claims `footprint` for a mesh unless the budget is spent."""
        if self.full:
            return False
        self.reserve(footprint)
        self.placed += 1
        return True

    def reserve(self, footprint: MeshFootprint) -> None:
        index, footprints = self._live()
        index.insert(*_native(footprint))
        footprints.append(footprint)

    def close(self) -> Occupancy:
        index, footprints = self._hand_over()
        return Occupancy(self.bounds, self.grid_size, index, footprints)


def empty_occupancy(region: RegionMap) -> Occupancy:
    """Nothing claimed, over `region`'s generic bounds."""
    generic = region.generic_region
    return Occupancy.empty((generic.bounds_min, generic.bounds_max))

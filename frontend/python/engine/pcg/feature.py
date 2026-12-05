"""Source-neutral map features and the FeatureSource protocol."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from enum import StrEnum
from functools import cached_property
from types import MappingProxyType
from typing import Protocol

import numpy as np

from engine.pcg.grid import CellKey, as_canonical


class GeomType(StrEnum):
    POINT = "point"
    LINE = "line"
    POLYGON = "polygon"
    MULTIPOLYGON = "multipolygon"


class Capability(StrEnum):
    POIS = "pois"
    WALKABILITY = "walkability"
    LANDUSE = "landuse"
    BUILDINGS = "buildings"


@dataclass(frozen=True, eq=False)
class Feature:
    """One map object: canonical geometry plus raw OSM-vocabulary tags.

    Multipolygons store all rings concatenated in `q`; `ring_offsets[k]` is the
    first vertex of ring k. Other geometry types leave `ring_offsets` unset.
    """

    source_id: str
    kind: str
    geom_type: GeomType
    q: np.ndarray
    tags: Mapping[str, str] = field(default_factory=dict)
    ring_offsets: np.ndarray | None = None

    def __post_init__(self) -> None:
        q = as_canonical(self.q).copy()
        if q.shape[0] == 0:
            raise ValueError(f"feature {self.source_id} has no vertices")
        minimum = {
            GeomType.POINT: 1,
            GeomType.LINE: 2,
            GeomType.POLYGON: 3,
            GeomType.MULTIPOLYGON: 3,
        }[GeomType(self.geom_type)]
        if q.shape[0] < minimum:
            raise ValueError(f"feature {self.source_id} has too few vertices")
        if (self.ring_offsets is None) != (
            self.geom_type != GeomType.MULTIPOLYGON
        ):
            raise ValueError("ring_offsets is required only for multipolygons")
        q.setflags(write=False)
        object.__setattr__(self, "q", q)
        object.__setattr__(self, "geom_type", GeomType(self.geom_type))
        object.__setattr__(self, "tags", MappingProxyType(dict(self.tags)))

    @cached_property
    def space_boxes(self) -> np.ndarray:
        """(k, 5) rows `(space, i_min, j_min, i_max, j_max)`, one per space
        the geometry touches (several only across planet cube faces)."""
        q = self.q
        lo, hi = q.min(axis=0), q.max(axis=0)
        if lo[0] == hi[0]:
            return np.array(
                [[lo[0], lo[1], lo[2], hi[1], hi[2]]], dtype=np.int64
            )
        rows = []
        for space in np.unique(q[:, 0]):
            part = q[q[:, 0] == space, 1:]
            lo, hi = part.min(axis=0), part.max(axis=0)
            rows.append((space, lo[0], lo[1], hi[0], hi[1]))
        return np.array(rows, dtype=np.int64)

    def rings(self) -> list[np.ndarray]:
        if self.geom_type != GeomType.MULTIPOLYGON:
            return [self.q]
        bounds = [*self.ring_offsets.tolist(), self.q.shape[0]]
        return [
            self.q[a:b] for a, b in zip(bounds[:-1], bounds[1:], strict=True)
        ]


class FeatureSource(Protocol):
    @property
    def source_id(self) -> str: ...

    @property
    def capabilities(self) -> frozenset[Capability]: ...

    def features(self, cells: Sequence[CellKey]) -> list[Feature]:
        """Features touching any of `cells`, sorted by `source_id`."""
        ...

    def inputs_hash(self, cells: Sequence[CellKey]) -> str:
        """Changes whenever `features(cells)` would change."""
        ...

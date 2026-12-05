"""Real-world OSM laid on a flat landscape.

The planet tiles under the landscape are read from a `TileStore` and their
lat/lon go through the tangent plane at `center`, the projection a
`FlatWorld` built with `FlatOsm.projection` dresses through, so pcg's sites
and the dressing around them agree to float precision.
"""

from __future__ import annotations

import math
from collections.abc import Iterable
from dataclasses import dataclass, field

import numpy as np

from engine.location.local_frame import EARTH_RADIUS_M, LocalFrame
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.osm_source import (
    DEFAULT_TILE_LOD,
    TileStore,
    convert_features,
    tile_key,
)
from engine.pcg.domains.flat import FlatDomain
from engine.pcg.domains.planet import PlanetDomain
from engine.pcg.feature import Capability
from engine.pcg.grid import CellKey, cells_of
from engine.pcg.sources.basic import MemorySource


def _points(record: GISFeature) -> np.ndarray:
    if record.geometry_type == "multipolygon":
        rings = [
            np.asarray(r, dtype=np.float64).reshape(-1, 2)
            for r in record.coordinates
        ]
        return np.concatenate(rings) if rings else np.zeros((0, 2))
    return np.asarray(record.coordinates, dtype=np.float64).reshape(-1, 2)


@dataclass(frozen=True)
class FlatOsm:
    """The OSM records wholly on `domain`'s landscape, whose center is
    `projection`'s origin; a record reaching past the landscape is dropped.
    `boxes` are the records' bounds in landscape meters from the min corner,
    (min x, min y, max x, max y) per record."""

    domain: FlatDomain
    projection: LocalFrame
    records: tuple[GISFeature, ...]
    boxes: np.ndarray = field(repr=False, compare=False)

    @classmethod
    def load(
        cls,
        store: TileStore,
        domain: FlatDomain,
        center: GlobalPosition,
        tile_lod: int = DEFAULT_TILE_LOD,
    ) -> FlatOsm:
        projection = LocalFrame(
            GlobalPosition(center.latitude, center.longitude, 0.0),
            EARTH_RADIUS_M,
        )
        half = domain.length_m / 2.0
        # Samples a quarter of a planet tile apart find every tile under the
        # landscape.
        tile_m = 0.5 * math.pi * EARTH_RADIUS_M / (1 << tile_lod)
        axis = np.linspace(
            -half, half, int(np.ceil(4.0 * domain.length_m / tile_m)) + 1
        )
        en = np.stack(np.meshgrid(axis, axis), axis=-1).reshape(-1, 2)
        latlon = projection.to_latlon(en)
        planet = PlanetDomain(EARTH_RADIUS_M, tile_lod)
        q = planet.latlon_to_canonical(latlon[:, 0], latlon[:, 1])
        keys = sorted(tile_key(cell) for cell in cells_of(q, tile_lod))
        payloads = store.load(keys)
        # A record crossing tile borders is stored whole in every tile.
        seen: set[tuple[str, int]] = set()
        records, boxes = [], []
        for key in keys:
            for item in payloads.get(key, []):
                record = GISFeature.from_dict(item)
                ident = (record.osm_type, record.osm_id)
                if ident in seen:
                    continue
                seen.add(ident)
                points = _points(record)
                if points.shape[0] == 0:
                    continue
                xy = projection.to_local(points) + half
                if np.any(xy < 0.0) or np.any(xy >= domain.length_m):
                    continue
                records.append(record)
                boxes.append([*xy.min(axis=0), *xy.max(axis=0)])
        return cls(
            domain,
            projection,
            tuple(records),
            np.asarray(boxes, dtype=np.float64).reshape(-1, 4),
        )

    def to_canonical(self, lat: np.ndarray, lon: np.ndarray) -> np.ndarray:
        en = self.projection.to_local(np.column_stack([lat, lon]))
        return self.domain.to_canonical(en + self.domain.length_m / 2.0)

    def source(
        self, capabilities: Iterable[Capability] | None = None
    ) -> MemorySource:
        """pcg's features of every record."""
        origin = self.projection.origin
        return MemorySource.of(
            convert_features(self.records, self.to_canonical),
            source_id=f"flat_osm:{origin.latitude!r},{origin.longitude!r}",
            capabilities=capabilities,
        )

    def _touching(self, cell: CellKey, ring: int) -> np.ndarray:
        size = self.domain.cell_size_m(cell)
        lo = np.array([cell.u - ring, cell.v - ring], dtype=np.float64) * size
        hi = (
            np.array([cell.u + 1 + ring, cell.v + 1 + ring], dtype=np.float64)
            * size
        )
        return np.all(self.boxes[:, :2] < hi, axis=1) & np.all(
            self.boxes[:, 2:] > lo, axis=1
        )

    def features(self, cell: CellKey) -> list[GISFeature]:
        """The records touching `cell`, as a planet tile stores them."""
        return [
            self.records[i] for i in np.flatnonzero(self._touching(cell, 0))
        ]

    def road_context(self, cell: CellKey) -> list[GISFeature]:
        """The highways of the cells around `cell` not touching it, which its
        road network meets at the seams."""
        around = self._touching(cell, 1) & ~self._touching(cell, 0)
        return [
            self.records[i]
            for i in np.flatnonzero(around)
            if "highway" in self.records[i].tags
        ]

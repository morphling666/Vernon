from __future__ import annotations

import numpy as np

from engine.location.osm_gis import (
    GISFeature,
    GlobalPosition,
    estimate_road_width_meters,
)
from engine.location.placement.config import PlacementConfig
from engine.location.placement.geometry import (
    _points_in_polygon,
    _segment_distances,
)
from engine.location.placement.models import LayerType, SemanticRegion
from engine.location.placement.osm_semantics import (
    _biome_of,
    _layer_type_of,
    _lonlat_ring_to_local,
    _polygon_rings,
    _semantic_kind_of,
    _waterway_half_width_meters,
)


class RegionMap:
    """Local-frame view of the OSM features around an anchor."""

    @staticmethod
    def ring_bboxes(
        rings: list[np.ndarray],
    ) -> list[tuple[np.ndarray, np.ndarray]]:
        return [(ring.min(axis=0), ring.max(axis=0)) for ring in rings]

    def __init__(
        self,
        features: list[GISFeature],
        anchor: GlobalPosition,
        cfg: PlacementConfig | None = None,
    ):
        self._anchor = anchor
        self.cfg = cfg or PlacementConfig()
        self.semantic_regions: list[SemanticRegion] = []
        self.plantable: list[tuple[GISFeature, str, np.ndarray]] = []
        self.building_rings: list[np.ndarray] = []
        self.water_rings: list[np.ndarray] = []
        road_a: list[np.ndarray] = []
        road_b: list[np.ndarray] = []
        road_buf: list[float] = []
        water_a: list[np.ndarray] = []
        water_b: list[np.ndarray] = []
        water_buf: list[float] = []

        for feature in features:
            layer_type = _layer_type_of(feature)
            if layer_type == LayerType.ROAD:
                local = _lonlat_ring_to_local(feature.coordinates, self._anchor)
                if local.shape[0] >= 2:
                    self.semantic_regions.append(
                        SemanticRegion(
                            LayerType.ROAD.value, feature, line=local
                        )
                    )
                self._add_road(feature, road_a, road_b, road_buf)
                continue
            if (
                layer_type == LayerType.WATER
                and feature.geometry_type == "line"
            ):
                local = _lonlat_ring_to_local(feature.coordinates, self._anchor)
                if local.shape[0] >= 2:
                    self.semantic_regions.append(
                        SemanticRegion(
                            LayerType.WATER.value, feature, line=local
                        )
                    )
                self._add_water_line(feature, water_a, water_b, water_buf)
                continue
            rings = [
                _lonlat_ring_to_local(r, anchor)
                for r in _polygon_rings(feature)
            ]
            rings = [r for r in rings if r.shape[0] >= 3]
            if not rings:
                continue
            outer = max(rings, key=lambda r: r.shape[0])
            semantic_kind = _semantic_kind_of(feature, self.cfg)
            if semantic_kind is not None:
                self.semantic_regions.append(
                    SemanticRegion(
                        semantic_kind,
                        feature,
                        ring=outer,
                        biome=_biome_of(feature, self.cfg),
                    )
                )
            if layer_type == LayerType.BUILDING:
                self.building_rings.extend(rings)
            elif layer_type == LayerType.WATER:
                self.water_rings.extend(rings)
            biome = _biome_of(feature, self.cfg)
            if layer_type == LayerType.LANDUSE and biome is not None:
                self.plantable.append((feature, biome, outer))

        self.road_a = (
            np.vstack(road_a) if road_a else np.zeros((0, 2), np.float64)
        )
        self.road_b = (
            np.vstack(road_b) if road_b else np.zeros((0, 2), np.float64)
        )
        self.road_buffer = (
            np.asarray(road_buf, np.float64)
            if road_buf
            else np.zeros((0,), np.float64)
        )
        self.water_a = (
            np.vstack(water_a) if water_a else np.zeros((0, 2), np.float64)
        )
        self.water_b = (
            np.vstack(water_b) if water_b else np.zeros((0, 2), np.float64)
        )
        self.water_buffer = (
            np.asarray(water_buf, np.float64)
            if water_buf
            else np.zeros((0,), np.float64)
        )
        self.building_ring_bboxes = self.ring_bboxes(self.building_rings)
        self.water_ring_bboxes = self.ring_bboxes(self.water_rings)

    def _add_road(self, feature, road_a, road_b, road_buf):
        if feature.geometry_type not in ("line", "polygon"):
            return
        local = _lonlat_ring_to_local(feature.coordinates, self._anchor)
        if local.shape[0] < 2:
            return
        half_width = estimate_road_width_meters(feature.tags) * 0.5
        for i in range(local.shape[0] - 1):
            road_a.append(local[i])
            road_b.append(local[i + 1])
            road_buf.append(half_width)

    def _add_water_line(self, feature, water_a, water_b, water_buf):
        local = _lonlat_ring_to_local(feature.coordinates, self._anchor)
        if local.shape[0] < 2:
            return
        half_width = _waterway_half_width_meters(feature.tags, self.cfg)
        for i in range(local.shape[0] - 1):
            water_a.append(local[i])
            water_b.append(local[i + 1])
            water_buf.append(half_width)

    def excluded(self, points: np.ndarray, margin: float) -> np.ndarray:
        """Bool mask (N,) of points blocked by a road, building, or water."""
        if points.shape[0] == 0:
            return np.zeros(0, dtype=bool)
        blocked = np.zeros(points.shape[0], dtype=bool)
        for ring, (min_xy, max_xy) in zip(
            self.building_rings, self.building_ring_bboxes, strict=True
        ):
            maybe = np.all((points >= min_xy) & (points <= max_xy), axis=1)
            if maybe.any():
                blocked[maybe] |= _points_in_polygon(points[maybe], ring)
        for ring, (min_xy, max_xy) in zip(
            self.water_rings, self.water_ring_bboxes, strict=True
        ):
            maybe = np.all((points >= min_xy) & (points <= max_xy), axis=1)
            if maybe.any():
                blocked[maybe] |= _points_in_polygon(points[maybe], ring)
        if self.water_a.shape[0] > 0:
            dist = _segment_distances(points, self.water_a, self.water_b)
            max_buf = float(self.water_buffer.max()) + margin
            near = dist <= max_buf
            if near.any():
                blocked |= (
                    self._linear_blocked(
                        points,
                        self.water_a,
                        self.water_b,
                        self.water_buffer,
                        margin,
                    )
                    & near
                )
        if self.road_a.shape[0] > 0:
            dist = _segment_distances(points, self.road_a, self.road_b)
            # A point is on/too-near a road if it is within that road's
            # half-width + safety margin. We use the max buffer as a cheap
            # conservative gate: anything farther than max_buf+margin is safe.
            max_buf = float(self.road_buffer.max()) + margin
            near = dist <= max_buf
            if near.any():
                # Refine only the near candidates against per-segment buffers.
                blocked |= (
                    self._linear_blocked(
                        points,
                        self.road_a,
                        self.road_b,
                        self.road_buffer,
                        margin,
                    )
                    & near
                )
        return blocked

    def _linear_blocked(
        self,
        points: np.ndarray,
        seg_a: np.ndarray,
        seg_b: np.ndarray,
        seg_buffer: np.ndarray,
        margin: float,
    ) -> np.ndarray:
        if points.shape[0] == 0 or seg_a.shape[0] == 0:
            return np.zeros(points.shape[0], dtype=bool)
        ab = seg_b - seg_a
        ab_len2 = np.einsum("ij,ij->i", ab, ab) + 1e-18
        blocked = np.zeros(points.shape[0], dtype=bool)
        chunk = max(1, 2_000_000 // max(1, seg_a.shape[0]))
        buf = seg_buffer + margin
        for start in range(0, points.shape[0], chunk):
            p = points[start : start + chunk]
            ap = p[:, None, :] - seg_a[None, :, :]
            raw_t = np.einsum("nsj,sj->ns", ap, ab) / ab_len2[None, :]
            t = np.clip(raw_t, 0, 1)
            proj = seg_a[None, :, :] + t[:, :, None] * ab[None, :, :]
            d = np.linalg.norm(p[:, None, :] - proj, axis=2)
            blocked[start : start + chunk] = (d <= buf[None, :]).any(axis=1)
        return blocked

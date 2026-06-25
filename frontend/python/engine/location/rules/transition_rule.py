from __future__ import annotations

import math

import numpy as np

from engine.location import placement as p


class TransitionRule:
    transition_pair = p.TRANSITION_NONE

    def classify_layer(
        self,
        region: p.RegionMap,
        cell_en: np.ndarray,
        raster: p.RegionLayerRaster,
    ) -> None:
        return

    def apply_layer_weights(self, grid: p.LayerWeightGrid) -> None:
        return


class TransitionRuleFactory:
    _registry: dict[frozenset[str], type[TransitionRule]] = {}

    @classmethod
    def register(cls, *kinds: str):
        key = frozenset(str(kind) for kind in kinds)

        def decorator(rule_cls: type[TransitionRule]) -> type[TransitionRule]:
            cls._registry[key] = rule_cls
            return rule_cls

        return decorator

    @classmethod
    def registered_keys(cls) -> set[frozenset[str]]:
        return set(cls._registry)

    @classmethod
    def build(cls) -> dict[frozenset[str], TransitionRule]:
        return {key: rule_cls() for key, rule_cls in cls._registry.items()}


@TransitionRuleFactory.register(p.SemanticKind.PARK, p.SemanticKind.ROAD)
class ParkRoadTransitionRule(TransitionRule):
    transition_pair = p.TRANSITION_PARK_ROAD

    def classify_layer(
        self,
        region: p.RegionMap,
        cell_en: np.ndarray,
        raster: p.RegionLayerRaster,
    ) -> None:
        road_a, road_b, road_buffer = region.line_segments(p.SemanticKind.ROAD)
        if cell_en.shape[0] == 0 or road_a.shape[0] == 0:
            return
        green_rings = [
            semantic.ring
            for semantic in region.semantic_regions
            if semantic.ring is not None
            and semantic.kind in p.GREEN_REGION_KINDS
        ]
        if not green_rings:
            return

        candidates = raster.kinds == p.LAYER_KIND_DIRT
        if not np.any(candidates):
            return

        green_a, green_b = p._ring_boundary_segments(green_rings)
        if green_a.shape[0] == 0:
            return

        pts = cell_en[candidates]
        green_dist = p._segment_distances(pts, green_a, green_b)
        road_center_dist = p._segment_distances(pts, road_a, road_b)
        road_edge_dist = np.maximum(
            road_center_dist - float(road_buffer.max()), 0.0
        )
        near_transition = (green_dist <= region.cfg.transition_radius) & (
            road_edge_dist <= region.cfg.transition_radius
        )
        if not np.any(near_transition):
            return

        candidate_indices = np.flatnonzero(candidates)
        transition_indices = candidate_indices[near_transition]
        raster.kinds[transition_indices] = p.LAYER_KIND_GRASS
        raster.confidence[transition_indices] = region.cfg.transition_confidence
        raster.transition_pairs[transition_indices] = self.transition_pair

    def apply_layer_weights(self, grid: p.LayerWeightGrid) -> None:
        region = grid.region
        road_a, road_b, road_buffer = region.line_segments(p.SemanticKind.ROAD)
        if grid.cell_en.shape[0] == 0 or road_a.shape[0] == 0:
            return
        green_rings = [
            semantic.ring
            for semantic in region.semantic_regions
            if semantic.ring is not None
            and semantic.kind in p.GREEN_REGION_KINDS
        ]
        if not green_rings:
            return
        green_a, green_b = p._ring_boundary_segments(green_rings)
        if green_a.shape[0] == 0:
            return
        green_dist = p._segment_distances(grid.cell_en, green_a, green_b)
        road_center_dist = p._segment_distances(grid.cell_en, road_a, road_b)
        road_edge_dist = np.maximum(
            road_center_dist - float(road_buffer.max()), 0.0
        )
        mask = (green_dist <= region.cfg.transition_radius) & (
            road_edge_dist <= region.cfg.transition_radius
        )
        target = np.array([60.0, 25.0, 170.0, 0.0, 0.0], dtype=np.float32)
        grid.blend(mask, target, 0.45)


def _mesh(
    label: str,
    center: np.ndarray,
    yaw: float,
    seed: int,
    scale_range: tuple[float, float] = (0.65, 1.05),
) -> p.PlacedMesh:
    rng = np.random.default_rng(seed)
    return p.PlacedMesh(
        label=label,
        center=np.array([center[0], center[1]], dtype=np.float64),
        size_scale=float(rng.uniform(*scale_range)),
        yaw=float(yaw),
    )


def _open_gap_candidates(
    region: p.RegionMap,
    starts_a: np.ndarray,
    ends_a: np.ndarray,
    starts_b: np.ndarray,
    ends_b: np.ndarray,
    max_candidates: int = 96,
) -> list[tuple[int, np.ndarray, float]]:
    if starts_a.shape[0] == 0 or starts_b.shape[0] == 0:
        return []
    candidates: list[tuple[int, np.ndarray, float]] = []
    for idx in range(starts_a.shape[0]):
        a = starts_a[idx]
        b = ends_a[idx]
        d = b - a
        length = float(np.linalg.norm(d))
        if length < 1e-6:
            continue
        tangent = d / length
        yaw = float(math.atan2(tangent[1], tangent[0]))
        count = max(1, int(length // 28.0))
        for step in range(count):
            t = (step + 0.5) / count
            edge_point = a * (1.0 - t) + b * t
            other_point, gap = _nearest_point_on_segments(
                edge_point, starts_b, ends_b
            )
            if gap < 18.0 or gap > 450.0:
                continue
            direction = (other_point - edge_point) / max(gap, 1e-6)
            fractions = _gap_fractions(gap)
            for row, fraction in enumerate(fractions):
                center = edge_point + direction * (gap * fraction)
                lateral = ((idx + step + row) % 3 - 1) * 2.0
                center = center + tangent * lateral
                if region.exclude_all(center.reshape(1, 2))[0]:
                    continue
                candidate_idx = idx * 10_000 + step * 100 + row
                candidates.append((candidate_idx, center, yaw))
                if len(candidates) >= max_candidates:
                    return candidates
    return candidates


def _segments_for_kind(
    region: p.RegionMap, kind: str
) -> tuple[np.ndarray, np.ndarray]:
    starts: list[np.ndarray] = []
    ends: list[np.ndarray] = []
    for semantic in region.semantic_regions:
        if semantic.kind != kind:
            continue
        if semantic.ring is not None:
            seg_a, seg_b = p._ring_boundary_segments([semantic.ring])
        elif semantic.line is not None and semantic.line.shape[0] >= 2:
            seg_a = semantic.line[:-1]
            seg_b = semantic.line[1:]
        else:
            continue
        starts.extend(seg_a)
        ends.extend(seg_b)
    if not starts:
        empty = np.zeros((0, 2), dtype=np.float64)
        return empty, empty
    return (
        np.asarray(starts, dtype=np.float64),
        np.asarray(ends, dtype=np.float64),
    )


def _nearest_point_on_segments(
    point: np.ndarray, starts: np.ndarray, ends: np.ndarray
) -> tuple[np.ndarray, float]:
    d = ends - starts
    length2 = np.einsum("ij,ij->i", d, d) + 1e-18
    t = np.einsum("ij,ij->i", point[None, :] - starts, d) / length2
    t = np.clip(t, 0.0, 1.0)
    projected = starts + d * t[:, None]
    distances = np.linalg.norm(projected - point[None, :], axis=1)
    idx = int(np.argmin(distances))
    return projected[idx], float(distances[idx])


def _gap_fractions(gap: float) -> tuple[float, ...]:
    if gap <= 90.0:
        return (0.35, 0.5, 0.65)
    row_count = int(np.clip(gap // 32.0, 4.0, 10.0))
    return tuple(float(value) for value in np.linspace(0.18, 0.82, row_count))


def _baked_scatter_field(
    center: np.ndarray,
    region_kind: str,
    idx: int,
    labels: tuple[str, ...],
    salt: int,
    assets: dict[str, p.PlacementAsset] | None = None,
    radius: float = 8.0,
    density: float = 0.09,
    min_spacing: float = 0.7,
) -> p.BakedScatterField:
    weight = 1.0 / max(1, len(labels))
    return p.BakedScatterField(
        region_kind=region_kind,
        config=p.FieldConfig(
            shape=p.FieldShape(
                points=np.array([[center[0], center[1]]], dtype=np.float64),
                radius=radius,
            ),
            seed=p._seed_from_id(idx + 1, salt),
            spawn_types=[
                p.FieldEntry(
                    label=label,
                    weight=weight,
                    scale_range=(
                        assets[label].scale_range
                        if assets is not None and label in assets
                        else (0.55, 0.95)
                    ),
                )
                for label in labels
            ],
            density=density,
            max_count=max(1, int(radius * radius * density)),
            min_spacing=min_spacing,
        ),
    )


def build_transition_rules() -> dict[frozenset[str], TransitionRule]:
    return TransitionRuleFactory.build()

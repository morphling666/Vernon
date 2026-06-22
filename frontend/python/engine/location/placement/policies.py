from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Mapping

import numpy as np

from engine.location.placement.footprint import (
    PlacementContext,
    try_place_mesh,
)
from engine.location.placement.geometry import (
    _cluster_anchors,
    _points_in_polygon,
    _ring_area_centroid,
)
from engine.location.placement.models import (
    AnchorClusterTheme,
    MeshFootprint,
    OpenGapTheme,
    PlacedMesh,
    PlacementAsset,
    SemanticRegion,
    SpawnCategory,
    SpawnField,
    SpawnFieldShape,
    SpawnFieldTheme,
    SpawnTypeWeight,
)
from engine.location.placement.scatter import (
    _place_clustered_vegetation,
    _seed_from_id,
)


@dataclass
class LayerEdit:
    target_weights: np.ndarray
    strength: float


@dataclass
class PlacementContribution:
    meshes: list[PlacedMesh] = field(default_factory=list)
    spawn_fields: list[SpawnField] = field(default_factory=list)
    layer_edits: list[LayerEdit] = field(default_factory=list)


@dataclass
class PlacementPolicyContext:
    placement: PlacementContext
    semantic: SemanticRegion
    budget: int | None = None
    meshes: list[PlacedMesh] = field(default_factory=list)
    spawn_fields: list[SpawnField] = field(default_factory=list)
    reserved_zones: list[MeshFootprint] = field(default_factory=list)


class PlacementPolicy:
    def apply(self, ctx: PlacementPolicyContext) -> PlacementContribution:
        return PlacementContribution()


def _label_value(label: str) -> str:
    return label


def _scale_for(
    label: str,
    assets: Mapping[str, PlacementAsset] | None = None,
) -> tuple[float, float]:
    label_value = _label_value(label)
    if assets is not None and label_value in assets:
        return assets[label_value].scale_range
    return (0.55, 0.95)


def _mesh(
    label: str,
    center: np.ndarray,
    rng: np.random.Generator,
    yaw: float | None = None,
    assets: Mapping[str, PlacementAsset] | None = None,
) -> PlacedMesh:
    lo, hi = _scale_for(label, assets)
    return PlacedMesh(
        label=_label_value(label),
        center=np.array([center[0], center[1]], dtype=np.float64),
        size_scale=float(rng.uniform(lo, hi)),
        yaw=float(rng.uniform(0.0, 2.0 * math.pi) if yaw is None else yaw),
    )


def _valid_center(ctx: PlacementContext, center: np.ndarray) -> bool:
    point = center.reshape(1, 2)
    return not bool(ctx.region.excluded(point, ctx.cfg.road_safety_margin)[0])


def _try_region_mesh(
    ctx: PlacementContext,
    region: SemanticRegion,
    meshes: list[PlacedMesh],
    mesh: PlacedMesh,
) -> bool:
    if (
        region.ring is not None
        and not _points_in_polygon(mesh.center.reshape(1, 2), region.ring)[0]
    ):
        return False
    if not _valid_center(ctx, mesh.center):
        return False
    return try_place_mesh(ctx, meshes, mesh)


class AnchorClusterPolicy(PlacementPolicy):
    def __init__(
        self,
        themes: tuple[AnchorClusterTheme, ...] = (),
    ):
        self.themes = themes

    def apply(self, ctx: PlacementPolicyContext) -> PlacementContribution:
        region = ctx.semantic
        if region.ring is None:
            return PlacementContribution()
        if region.biome is not None and ctx.budget is not None:
            return PlacementContribution(
                meshes=_place_clustered_vegetation(
                    ctx.placement,
                    region.feature,
                    region.biome,
                    region.ring,
                    ctx.budget,
                ),
                spawn_fields=self._biome_spawn_fields(ctx),
            )

        plan = self._anchor_plan(region)
        if plan is None:
            return PlacementContribution()
        radius, anchors = plan
        meshes = self._place_meshes(ctx.placement, region, anchors)
        fields = self._place_spawn_fields(
            ctx.placement, region, anchors, radius
        )
        return PlacementContribution(meshes=meshes, spawn_fields=fields)

    def _anchor_plan(
        self, region: SemanticRegion
    ) -> tuple[float, list[np.ndarray]] | None:
        if region.ring is None:
            return None
        area, centroid = _ring_area_centroid(region.ring)
        if area <= 0.0:
            return None
        radius = float(np.clip(math.sqrt(area / math.pi) * 0.45, 8.0, 32.0))
        anchors = _cluster_anchors(
            region.ring,
            area,
            centroid,
            radius,
            np.random.default_rng(_seed_from_id(region.feature.osm_id, 0xCC)),
        )
        return radius, anchors

    def _place_meshes(
        self,
        ctx: PlacementContext,
        region: SemanticRegion,
        anchors: list[np.ndarray],
    ) -> list[PlacedMesh]:
        themes = self.themes
        if not themes:
            return []
        meshes: list[PlacedMesh] = []
        used_focals: set[str] = set()
        for idx, anchor in enumerate(anchors):
            theme = themes[(region.feature.osm_id + idx) % len(themes)]
            meshes.extend(
                self._place_theme(ctx, region, anchor, theme, idx, used_focals)
            )
        return meshes

    def _place_theme(
        self,
        ctx: PlacementContext,
        region: SemanticRegion,
        anchor: np.ndarray,
        theme: AnchorClusterTheme,
        anchor_idx: int,
        used_focals: set[str],
    ) -> list[PlacedMesh]:
        rng = np.random.default_rng(
            _seed_from_id(region.feature.osm_id, 0xD00 + anchor_idx)
        )
        meshes: list[PlacedMesh] = []
        assets = ctx.cfg.theme_library.assets
        focal_labels = theme.focal_labels
        focals = [
            label for label in focal_labels if label not in used_focals
        ] or list(focal_labels)
        if not focals:
            return meshes
        focal = focals[(region.feature.osm_id + anchor_idx) % len(focals)]
        focal_mesh = _mesh(focal, anchor, rng, assets=assets)
        if _try_region_mesh(ctx, region, meshes, focal_mesh):
            used_focals.add(focal)

        companion_radius = theme.anchor_radius_range
        for i, label in enumerate(theme.companion_labels):
            angle = float(
                rng.uniform(0.0, 2.0 * math.pi) + math.pi * (i + 0.25)
            )
            radius = float(rng.uniform(*companion_radius))
            center = anchor + np.array(
                [math.cos(angle) * radius, math.sin(angle) * radius],
                dtype=np.float64,
            )
            _try_region_mesh(
                ctx,
                region,
                meshes,
                _mesh(label, center, rng, yaw=angle + math.pi, assets=assets),
            )

        signatures = [
            label for label in theme.signature_labels if label != focal
        ]
        for i, label in enumerate(signatures):
            angle = float(
                rng.uniform(0.0, 2.0 * math.pi)
                + (2.0 * math.pi * i / max(1, len(signatures)))
            )
            radius = float(rng.uniform(6.0, 14.0))
            center = anchor + np.array(
                [math.cos(angle) * radius, math.sin(angle) * radius],
                dtype=np.float64,
            )
            _try_region_mesh(
                ctx,
                region,
                meshes,
                _mesh(label, center, rng, yaw=angle + math.pi, assets=assets),
            )

        for i in range(3):
            if not theme.scenic_labels:
                break
            label_idx = (region.feature.osm_id + anchor_idx + i) % len(
                theme.scenic_labels
            )
            label = theme.scenic_labels[label_idx]
            angle = float(
                rng.uniform(0.0, 2.0 * math.pi) + (math.pi * (i + 0.5))
            )
            radius = float(rng.uniform(12.0, 22.0))
            center = anchor + np.array(
                [math.cos(angle) * radius, math.sin(angle) * radius],
                dtype=np.float64,
            )
            _try_region_mesh(
                ctx,
                region,
                meshes,
                _mesh(label, center, rng, yaw=angle + math.pi, assets=assets),
            )

        supports = theme.support_labels
        count = min(len(supports), 7)
        angle_offset = float(rng.uniform(0.0, 2.0 * math.pi))
        for i in range(count):
            label = supports[(i + anchor_idx) % len(supports)]
            radius = float(rng.uniform(*theme.support_radius_range))
            angle = angle_offset + (2.0 * math.pi * i / max(1, count))
            center = anchor + np.array(
                [math.cos(angle) * radius, math.sin(angle) * radius],
                dtype=np.float64,
            )
            _try_region_mesh(
                ctx,
                region,
                meshes,
                _mesh(label, center, rng, yaw=angle + math.pi, assets=assets),
            )
        return meshes

    def _place_spawn_fields(
        self,
        ctx: PlacementContext,
        region: SemanticRegion,
        anchors: list[np.ndarray],
        radius: float,
    ) -> list[SpawnField]:
        themes = self.themes
        if not themes:
            if region.biome is not None:
                return self._biome_spawn_fields(
                    PlacementPolicyContext(ctx, region, None)
                )
            return []
        if region.biome is not None and all(
            theme.spawn_field_mode == "biome" for theme in themes
        ):
            return self._biome_spawn_fields(
                PlacementPolicyContext(ctx, region, None)
            )
        fields: list[SpawnField] = []
        for idx, anchor in enumerate(anchors):
            theme = themes[(region.feature.osm_id + idx) % len(themes)]
            fields.append(
                self._theme_spawn_field(ctx, region, anchor, radius, theme, idx)
            )
        return fields

    def _biome_spawn_fields(
        self, ctx: PlacementPolicyContext
    ) -> list[SpawnField]:
        region = ctx.semantic
        plan = self._anchor_plan(region)
        if plan is None:
            return []
        radius, anchors = plan
        biome = region.biome or region.kind
        eligible = [
            (veg, float(weight))
            for veg in ctx.placement.cfg.vegetation
            if (weight := veg.rarity.get(biome, 0.0)) > 0.0
        ]
        if not eligible:
            return []
        spawn_types = [
            SpawnTypeWeight(
                label=veg.label,
                weight=weight,
                scale_range=veg.size_range,
            )
            for veg, weight in eligible
        ]
        density = sum(
            weight / max(veg.spacing * veg.spacing, 1e-6)
            for veg, weight in eligible
        )
        min_spacing = min(veg.spacing for veg, _ in eligible)
        max_count = sum(veg.num_limit for veg, _ in eligible)
        return [
            SpawnField(
                field_id=(
                    f"{SpawnCategory.VEGETATION.value}:"
                    f"{region.feature.osm_id}:{biome}:{idx}"
                ),
                category=SpawnCategory.VEGETATION.value,
                region_kind=biome,
                shape=SpawnFieldShape(
                    points=np.array([[anchor[0], anchor[1]]], dtype=np.float64),
                    radius=radius,
                ),
                seed=_seed_from_id(region.feature.osm_id, 0x51A7 + idx),
                spawn_types=spawn_types,
                density=float(density),
                max_count=max_count,
                min_spacing=float(min_spacing),
            )
            for idx, anchor in enumerate(anchors)
        ]

    def _theme_spawn_field(
        self,
        ctx: PlacementContext,
        region: SemanticRegion,
        anchor: np.ndarray,
        radius: float,
        theme: AnchorClusterTheme,
        anchor_idx: int,
    ) -> SpawnField:
        labels = theme.field_labels or theme.support_labels
        weight = 1.0 / max(1, len(labels))
        spawn_types = [
            SpawnTypeWeight(
                label=label,
                weight=weight,
                scale_range=_scale_for(label, ctx.cfg.theme_library.assets),
            )
            for label in labels
        ]
        return SpawnField(
            field_id=(
                f"{SpawnCategory.VEGETATION.value}:"
                f"{region.feature.osm_id}:{theme.theme_id}:{anchor_idx}"
            ),
            category=SpawnCategory.VEGETATION.value,
            region_kind=theme.theme_id,
            shape=SpawnFieldShape(
                points=np.array([[anchor[0], anchor[1]]], dtype=np.float64),
                radius=radius,
            ),
            seed=_seed_from_id(region.feature.osm_id, 0x51A7 + anchor_idx),
            spawn_types=spawn_types,
            density=0.08,
            max_count=max(1, int(radius * radius * 0.08)),
            min_spacing=0.75,
        )


@dataclass(frozen=True)
class _OpenGapPlan:
    spec: OpenGapTheme
    candidates: tuple[tuple[int, np.ndarray, float], ...]


class OpenGapPolicy(PlacementPolicy):
    def __init__(self, specs: tuple[OpenGapTheme, ...] | None = None):
        self.specs = specs

    def apply(self, ctx: PlacementPolicyContext) -> PlacementContribution:
        specs = self.specs or tuple(
            ctx.placement.cfg.theme_library.open_gap_themes.values()
        )
        plan = self._open_gap_plan(ctx.placement, ctx.budget, specs)
        meshes = self._place_meshes(ctx.placement, ctx.budget, plan)
        fields = self._place_spawn_fields(ctx.placement, ctx.budget, plan)
        return PlacementContribution(meshes=meshes, spawn_fields=fields)

    def _open_gap_plan(
        self,
        ctx: PlacementContext,
        budget: int | None,
        specs: tuple[OpenGapTheme, ...],
    ) -> tuple[_OpenGapPlan, ...]:
        open_gap_budget = int(budget or 0)
        if open_gap_budget <= 0:
            return ()

        from engine.location.rules import transition_rule as transition

        plans: list[_OpenGapPlan] = []
        planned_count = 0
        for spec in specs:
            starts_a, ends_a = transition._segments_for_kind(
                ctx.region, spec.kind_a
            )
            starts_b, ends_b = transition._segments_for_kind(
                ctx.region, spec.kind_b
            )
            candidates = transition._open_gap_candidates(
                ctx.region,
                starts_a,
                ends_a,
                starts_b,
                ends_b,
                max_candidates=open_gap_budget - planned_count,
            )
            if candidates:
                plans.append(_OpenGapPlan(spec, tuple(candidates)))
                planned_count += len(candidates)
            if planned_count >= open_gap_budget:
                break
        return tuple(plans)

    def _place_meshes(
        self,
        ctx: PlacementContext,
        budget: int | None,
        plan: tuple[_OpenGapPlan, ...],
    ) -> list[PlacedMesh]:
        from engine.location.rules import transition_rule as transition

        open_gap_budget = int(budget or 0)
        meshes: list[PlacedMesh] = []
        for gap in plan:
            for candidate_idx, center, yaw in gap.candidates:
                label = gap.spec.mesh_labels[
                    candidate_idx % len(gap.spec.mesh_labels)
                ]
                try_place_mesh(
                    ctx,
                    meshes,
                    transition._mesh(
                        label,
                        center,
                        yaw,
                        _seed_from_id(candidate_idx + 1, gap.spec.mesh_salt),
                        _scale_for(label, ctx.cfg.theme_library.assets),
                    ),
                )
                if len(meshes) >= open_gap_budget:
                    return meshes[:open_gap_budget]
        return meshes

    def _place_spawn_fields(
        self,
        ctx: PlacementContext,
        budget: int | None,
        plan: tuple[_OpenGapPlan, ...],
    ) -> list[SpawnField]:
        from engine.location.rules import transition_rule as transition

        open_gap_budget = int(budget or 0)
        fields: list[SpawnField] = []
        for gap in plan:
            for candidate_idx, center, _ in gap.candidates:
                fields.append(
                    transition._spawn_field(
                        center,
                        gap.spec.region_kind,
                        candidate_idx,
                        gap.spec.field_labels,
                        gap.spec.field_salt,
                        ctx.cfg.theme_library.assets,
                        gap.spec.radius,
                        gap.spec.density,
                        gap.spec.min_spacing,
                    )
                )
                if len(fields) >= open_gap_budget:
                    return fields[:open_gap_budget]
        return fields


class SpawnFieldPolicy(PlacementPolicy):
    def __init__(self, theme: SpawnFieldTheme):
        self.theme = theme

    def apply(self, ctx: PlacementPolicyContext) -> PlacementContribution:
        region = ctx.semantic
        if region.ring is None:
            return PlacementContribution()
        area, centroid = _ring_area_centroid(region.ring)
        if area <= 0.0:
            return PlacementContribution()
        radius = float(math.sqrt(area / math.pi))
        weight = 1.0 / max(1, len(self.theme.spawn_types))
        field = SpawnField(
            field_id=(
                f"{self.theme.category}:"
                f"{region.feature.osm_id}:{self.theme.theme_id}:0"
            ),
            category=self.theme.category,
            region_kind=self.theme.theme_id,
            shape=SpawnFieldShape(
                points=np.array([[centroid[0], centroid[1]]], dtype=np.float64),
                radius=radius,
            ),
            seed=_seed_from_id(region.feature.osm_id, 0x5F1E1D),
            spawn_types=[
                SpawnTypeWeight(label=label, weight=weight)
                for label in self.theme.spawn_types
            ],
            density=float(self.theme.density),
            max_count=self.theme.max_count,
            min_spacing=float(self.theme.min_spacing),
        )
        return PlacementContribution(spawn_fields=[field])


def boundary_mesh(
    label: str,
    center: np.ndarray,
    yaw: float,
    size_scale: float = 0.85,
) -> PlacedMesh:
    return PlacedMesh(
        label=_label_value(label),
        center=np.array([center[0], center[1]], dtype=np.float64),
        size_scale=float(size_scale),
        yaw=float(yaw),
    )


def boundary_vegetation_field(
    region: SemanticRegion,
    center: np.ndarray,
    region_kind: str,
    idx: int,
    labels: tuple[str, ...],
    radius: float,
    density: float,
    min_spacing: float,
    assets: Mapping[str, PlacementAsset] | None = None,
) -> SpawnField:
    weight = 1.0 / max(1, len(labels))
    return SpawnField(
        field_id=(
            f"{SpawnCategory.VEGETATION.value}:"
            f"{region.feature.osm_id}:{region_kind}:{idx}"
        ),
        category=SpawnCategory.VEGETATION.value,
        region_kind=region_kind,
        shape=SpawnFieldShape(
            points=np.array([[center[0], center[1]]], dtype=np.float64),
            radius=radius,
        ),
        seed=_seed_from_id(region.feature.osm_id, 0xB000 + idx),
        spawn_types=[
            SpawnTypeWeight(
                label=_label_value(label),
                weight=weight,
                scale_range=_scale_for(label, assets),
            )
            for label in labels
        ],
        density=density,
        max_count=max(1, int(radius * radius * density)),
        min_spacing=min_spacing,
    )


def _spawn_field_meshes(
    ctx: PlacementContext,
    region: SemanticRegion,
    field: SpawnField,
    yaw: float,
    mesh_labels: tuple[str, ...],
) -> list[PlacedMesh]:
    meshes: list[PlacedMesh] = []
    tangent = np.array([math.cos(yaw), math.sin(yaw)], dtype=np.float64)
    normal = np.array([-tangent[1], tangent[0]], dtype=np.float64)
    mesh_label_values = {_label_value(label) for label in mesh_labels}
    mesh_types = [
        entry for entry in field.spawn_types if entry.label in mesh_label_values
    ]
    for idx, entry in enumerate(mesh_types):
        rng = np.random.default_rng(_seed_from_id(field.seed, 0x500 + idx))
        side = -1.0 if idx % 2 else 1.0
        offset = normal * (field.radius * 0.72 * side)
        jitter = tangent * float(rng.uniform(-1.5, 1.5))
        center = field.center + offset + jitter
        if (
            region.ring is not None
            and not _points_in_polygon(center.reshape(1, 2), region.ring)[0]
        ):
            center = field.center - offset + jitter
        if (
            region.ring is not None
            and not _points_in_polygon(center.reshape(1, 2), region.ring)[0]
        ):
            continue
        if ctx.region.excluded(center.reshape(1, 2), 0.0)[0]:
            continue
        scale_range = entry.scale_range or _scale_for(
            entry.label, ctx.cfg.theme_library.assets
        )
        mesh = PlacedMesh(
            label=entry.label,
            center=np.array([center[0], center[1]], dtype=np.float64),
            size_scale=float(rng.uniform(*scale_range)),
            yaw=float(rng.uniform(0.0, 2.0 * math.pi)),
        )
        try_place_mesh(ctx, meshes, mesh)
    return meshes


def _sample_boundary_with_yaw(
    region: SemanticRegion,
) -> list[tuple[np.ndarray, float]]:
    if region.ring is None:
        return []
    from engine.location.placement.geometry import _ring_boundary_segments

    starts, ends = _ring_boundary_segments([region.ring])
    if starts.shape[0] == 0:
        return []
    samples: list[tuple[np.ndarray, float]] = []
    for idx in range(starts.shape[0]):
        a = starts[idx]
        b = ends[idx]
        d = b - a
        length = float(np.linalg.norm(d))
        if length < 1e-6:
            continue
        yaw = float(math.atan2(d[1], d[0]))
        count = max(1, int(length // 18.0))
        for step in range(count):
            t = (step + 0.5) / count
            samples.append((a * (1.0 - t) + b * t, yaw))
    return samples


class BoundaryBandPolicy(PlacementPolicy):
    def __init__(self, region_kind: str):
        self.region_kind = region_kind

    def apply(self, ctx: PlacementPolicyContext) -> PlacementContribution:
        if self.region_kind == "residential_edge":
            return self._residential(ctx)
        if self.region_kind == "water_bank":
            return self._water(ctx)
        if self.region_kind == "road_shoulder":
            return self._road(ctx)
        return PlacementContribution()

    def _residential(
        self, ctx: PlacementPolicyContext
    ) -> PlacementContribution:
        samples = _sample_boundary_with_yaw(ctx.semantic)
        theme = ctx.placement.cfg.theme_library.boundary_themes[
            self.region_kind
        ]
        meshes: list[PlacedMesh] = []
        for idx, (point, yaw) in enumerate(samples):
            if ctx.placement.region.excluded(point.reshape(1, 2), 0.0)[0]:
                continue
            label = theme.mesh_labels[idx % len(theme.mesh_labels)]
            try_place_mesh(
                ctx.placement,
                meshes,
                boundary_mesh(label, point, yaw, theme.mesh_scale),
            )
            if len(meshes) >= theme.max_count:
                break
        fields: list[SpawnField] = []
        for idx, (point, yaw) in enumerate(samples):
            if ctx.placement.region.excluded(point.reshape(1, 2), 0.0)[0]:
                continue
            field = boundary_vegetation_field(
                ctx.semantic,
                point,
                "residential_edge",
                idx,
                theme.field_labels,
                radius=theme.radius,
                density=theme.density,
                min_spacing=theme.min_spacing,
                assets=ctx.placement.cfg.theme_library.assets,
            )
            fields.append(field)
            meshes.extend(
                _spawn_field_meshes(
                    ctx.placement,
                    ctx.semantic,
                    field,
                    yaw,
                    theme.baked_field_labels,
                )
            )
            if len(fields) >= theme.max_count:
                break
        return PlacementContribution(meshes=meshes, spawn_fields=fields)

    def _water(self, ctx: PlacementPolicyContext) -> PlacementContribution:
        samples = _sample_boundary_with_yaw(ctx.semantic)
        theme = ctx.placement.cfg.theme_library.boundary_themes[
            self.region_kind
        ]
        meshes: list[PlacedMesh] = []
        for idx, (point, yaw) in enumerate(samples):
            label = theme.mesh_labels[idx % len(theme.mesh_labels)]
            try_place_mesh(
                ctx.placement,
                meshes,
                boundary_mesh(label, point, yaw, theme.mesh_scale),
            )
            if len(meshes) >= theme.max_count:
                break
        fields = [
            boundary_vegetation_field(
                ctx.semantic,
                point,
                "water_bank",
                idx,
                theme.field_labels,
                radius=theme.radius,
                density=theme.density,
                min_spacing=theme.min_spacing,
                assets=ctx.placement.cfg.theme_library.assets,
            )
            for idx, (point, _) in enumerate(samples)
        ][: theme.max_count]
        return PlacementContribution(meshes=meshes, spawn_fields=fields)

    def _road(self, ctx: PlacementPolicyContext) -> PlacementContribution:
        centers = self._shoulder_centers(ctx.placement, ctx.semantic)
        theme = ctx.placement.cfg.theme_library.boundary_themes[
            self.region_kind
        ]
        meshes: list[PlacedMesh] = []
        for idx, step, center, yaw in centers:
            label = theme.mesh_labels[(idx + step) % len(theme.mesh_labels)]
            try_place_mesh(
                ctx.placement,
                meshes,
                boundary_mesh(label, center, yaw, theme.mesh_scale),
            )
        fields = [
            boundary_vegetation_field(
                ctx.semantic,
                center,
                "road_shoulder",
                idx * 1000 + step,
                theme.field_labels,
                radius=theme.radius,
                density=theme.density,
                min_spacing=theme.min_spacing,
                assets=ctx.placement.cfg.theme_library.assets,
            )
            for idx, step, center, _ in centers
        ][: theme.max_count]
        return PlacementContribution(meshes=meshes, spawn_fields=fields)

    def _shoulder_centers(
        self, ctx: PlacementContext, region: SemanticRegion
    ) -> list[tuple[int, int, np.ndarray, float]]:
        if region.line is None or region.line.shape[0] < 2:
            return []
        centers: list[tuple[int, int, np.ndarray, float]] = []
        for idx in range(region.line.shape[0] - 1):
            a = region.line[idx]
            b = region.line[idx + 1]
            d = b - a
            length = float(np.linalg.norm(d))
            if length < 1e-6:
                continue
            tangent = d / length
            normal = np.array([-tangent[1], tangent[0]], dtype=np.float64)
            count = max(1, int(length // 36.0))
            for step in range(count):
                t = (step + 0.5) / count
                center = a * (1.0 - t) + b * t
                center = center + normal * (
                    ctx.region.cfg.road_safety_margin + 5.0
                )
                if ctx.region.excluded(center.reshape(1, 2), 0.0)[0]:
                    continue
                centers.append(
                    (idx, step, center, math.atan2(tangent[1], tangent[0]))
                )
                if len(centers) >= 24:
                    return centers
        return centers


__all__ = [
    "AnchorClusterPolicy",
    "BoundaryBandPolicy",
    "LayerEdit",
    "OpenGapPolicy",
    "PlacementContribution",
    "PlacementPolicy",
    "PlacementPolicyContext",
    "SpawnFieldPolicy",
]

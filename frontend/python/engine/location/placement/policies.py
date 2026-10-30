from __future__ import annotations

import math
from collections.abc import Iterable, Iterator
from dataclasses import dataclass, field
from typing import Mapping

import numpy as np

from engine.location.placement.footprint import (
    PlacementContext,
    mesh_footprint,
    try_place_mesh,
)
from engine.location.placement.geometry import (
    _cluster_anchors,
    _points_in_polygon,
    _ring_area_centroid,
)
from engine.location.placement.models import (
    AnchorClusterTheme,
    BakedScatterField,
    FieldConfig,
    FieldEntry,
    FieldShape,
    OpenGapTheme,
    PlacedMesh,
    PlacementAsset,
    RuntimeSpawnField,
    SemanticRegion,
)
from engine.location.placement.scatter import _seed_from_id


@dataclass
class PlacementContribution:
    meshes: list[PlacedMesh] = field(default_factory=list)
    baked_scatter_fields: list[BakedScatterField] = field(default_factory=list)
    spawn_fields: list[RuntimeSpawnField] = field(default_factory=list)


@dataclass
class PlacementPolicyContext:
    placement: PlacementContext
    semantic: SemanticRegion
    budget: int | None = None
    meshes: list[PlacedMesh] = field(default_factory=list)
    baked_scatter_fields: list[BakedScatterField] = field(default_factory=list)
    spawn_fields: list[RuntimeSpawnField] = field(default_factory=list)


class PlacementPolicy:
    def apply(self, ctx: PlacementPolicyContext) -> PlacementContribution:
        return PlacementContribution()


def _scale_for(
    label: str,
    assets: Mapping[str, PlacementAsset] | None = None,
) -> tuple[float, float]:
    if assets is not None and label in assets:
        return assets[label].scale_range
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
        label=label,
        center=np.array([center[0], center[1]], dtype=np.float64),
        size_scale=float(rng.uniform(lo, hi)),
        yaw=float(rng.uniform(0.0, 2.0 * math.pi) if yaw is None else yaw),
    )


def _valid_mesh_location(
    ctx: PlacementContext,
    mesh: PlacedMesh,
    owner: SemanticRegion | None = None,
) -> bool:
    footprint = mesh_footprint(mesh, cfg=ctx.cfg)
    return not bool(
        ctx.region.exclude_footprints(
            footprint.center.reshape(1, 2),
            np.array([footprint.radius], dtype=np.float64),
            ignore_region=owner,
        )[0]
    )


@dataclass
class Proposal:
    """A mesh a policy proposes. With `inside` it stands only inside
    `owner`'s ring; with `clear`, only clear of the regions that exclude
    meshes (roads, water, buildings), `owner` excepted."""

    mesh: PlacedMesh
    owner: SemanticRegion | None = None
    inside: bool = False
    clear: bool = False


def claim(
    ctx: PlacementContext,
    proposals: Iterable[Proposal],
    limit: int | None = None,
) -> list[PlacedMesh]:
    """The proposals that stand, in order, each claimed from `ctx.claims`,
    until `limit` stand or the claims' budget is spent. Policies propose;
    this is where placement checks and budgets apply."""
    placed: list[PlacedMesh] = []
    for proposal in proposals:
        if ctx.claims.full or (limit is not None and len(placed) >= limit):
            break
        mesh, owner = proposal.mesh, proposal.owner
        if (
            proposal.inside
            and owner is not None
            and owner.ring is not None
            and not ctx.region.inside(mesh.center, owner)[0]
        ):
            continue
        if proposal.clear and not _valid_mesh_location(ctx, mesh, owner):
            continue
        try_place_mesh(ctx, placed, mesh)
    return placed


def _in_region(mesh: PlacedMesh, region: SemanticRegion) -> Proposal:
    return Proposal(mesh, region, inside=True, clear=True)


def _field_config(
    center: np.ndarray,
    radius: float,
    seed: int,
    entries: list[FieldEntry],
    density: float,
    max_count: int | None,
    min_spacing: float,
) -> FieldConfig:
    return FieldConfig(
        shape=FieldShape(
            points=np.array([[center[0], center[1]]], dtype=np.float64),
            radius=radius,
        ),
        seed=seed,
        spawn_types=entries,
        density=density,
        max_count=max_count,
        min_spacing=min_spacing,
    )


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
        plan = self._anchor_plan(region)
        if plan is None:
            return PlacementContribution()
        radius, anchors = plan
        meshes = self._place_meshes(ctx.placement, region, anchors)
        fields = self._place_baked_scatter_fields(
            ctx.placement, region, anchors, radius
        )
        return PlacementContribution(meshes=meshes, baked_scatter_fields=fields)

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
            proposals = self._theme_proposals(
                ctx.cfg.theme_library.assets,
                region,
                anchor,
                theme,
                idx,
                used_focals,
            )
            placed = claim(ctx, proposals)
            # The next anchors prefer focals none stands for yet.
            if placed and placed[0] is proposals[0].mesh:
                used_focals.add(placed[0].label)
            meshes.extend(placed)
        return meshes

    def _theme_proposals(
        self,
        assets: Mapping[str, PlacementAsset],
        region: SemanticRegion,
        anchor: np.ndarray,
        theme: AnchorClusterTheme,
        anchor_idx: int,
        used_focals: set[str],
    ) -> list[Proposal]:
        """`theme` laid out around `anchor`: its focal first, then its
        companions, signatures, scenery and supports on rings."""
        rng = np.random.default_rng(
            _seed_from_id(region.feature.osm_id, 0xD00 + anchor_idx)
        )
        focal_labels = theme.focal_labels
        focals = [
            label for label in focal_labels if label not in used_focals
        ] or list(focal_labels)
        if not focals:
            return []
        focal = focals[(region.feature.osm_id + anchor_idx) % len(focals)]
        proposals = [
            _in_region(_mesh(focal, anchor, rng, assets=assets), region)
        ]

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
            proposals.append(
                _in_region(
                    _mesh(
                        label, center, rng, yaw=angle + math.pi, assets=assets
                    ),
                    region,
                )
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
            proposals.append(
                _in_region(
                    _mesh(
                        label, center, rng, yaw=angle + math.pi, assets=assets
                    ),
                    region,
                )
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
            proposals.append(
                _in_region(
                    _mesh(
                        label, center, rng, yaw=angle + math.pi, assets=assets
                    ),
                    region,
                )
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
            proposals.append(
                _in_region(
                    _mesh(
                        label, center, rng, yaw=angle + math.pi, assets=assets
                    ),
                    region,
                )
            )
        return proposals

    def _place_baked_scatter_fields(
        self,
        ctx: PlacementContext,
        region: SemanticRegion,
        anchors: list[np.ndarray],
        radius: float,
    ) -> list[BakedScatterField]:
        themes = self.themes
        if not themes:
            return []
        fields: list[BakedScatterField] = []
        for idx, anchor in enumerate(anchors):
            theme = themes[(region.feature.osm_id + idx) % len(themes)]
            fields.append(
                self._theme_baked_scatter_field(
                    ctx, region, anchor, radius, theme, idx
                )
            )
        return fields

    def _theme_baked_scatter_field(
        self,
        ctx: PlacementContext,
        region: SemanticRegion,
        anchor: np.ndarray,
        radius: float,
        theme: AnchorClusterTheme,
        anchor_idx: int,
    ) -> BakedScatterField:
        labels = theme.field_labels or theme.support_labels
        weight = 1.0 / max(1, len(labels))
        spawn_types = [
            FieldEntry(
                label=label,
                weight=weight,
                scale_range=_scale_for(label, ctx.cfg.theme_library.assets),
            )
            for label in labels
        ]
        return BakedScatterField(
            region_kind=theme.theme_id,
            config=_field_config(
                anchor,
                radius,
                _seed_from_id(region.feature.osm_id, 0x51A7 + anchor_idx),
                spawn_types,
                0.08,
                max(1, int(radius * radius * 0.08)),
                0.75,
            ),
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
        fields = self._place_baked_scatter_fields(
            ctx.placement, ctx.budget, plan
        )
        return PlacementContribution(meshes=meshes, baked_scatter_fields=fields)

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

        def proposals() -> Iterator[Proposal]:
            for gap in plan:
                labels = gap.spec.mesh_labels
                for candidate_idx, center, yaw in gap.candidates:
                    label = labels[candidate_idx % len(labels)]
                    mesh = transition._mesh(
                        label,
                        center,
                        yaw,
                        _seed_from_id(candidate_idx + 1, gap.spec.mesh_salt),
                        _scale_for(label, ctx.cfg.theme_library.assets),
                    )
                    yield Proposal(mesh, clear=True)

        return claim(ctx, proposals(), limit=int(budget or 0))

    def _place_baked_scatter_fields(
        self,
        ctx: PlacementContext,
        budget: int | None,
        plan: tuple[_OpenGapPlan, ...],
    ) -> list[BakedScatterField]:
        from engine.location.rules import transition_rule as transition

        open_gap_budget = int(budget or 0)
        fields: list[BakedScatterField] = []
        for gap in plan:
            for candidate_idx, center, _ in gap.candidates:
                fields.append(
                    transition._baked_scatter_field(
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


def boundary_mesh(
    label: str,
    center: np.ndarray,
    yaw: float,
    size_scale: float = 0.85,
) -> PlacedMesh:
    return PlacedMesh(
        label=label,
        center=np.array([center[0], center[1]], dtype=np.float64),
        size_scale=float(size_scale),
        yaw=float(yaw),
    )


def boundary_baked_scatter_field(
    region: SemanticRegion,
    center: np.ndarray,
    region_kind: str,
    idx: int,
    labels: tuple[str, ...],
    radius: float,
    density: float,
    min_spacing: float,
    assets: Mapping[str, PlacementAsset] | None = None,
) -> BakedScatterField:
    weight = 1.0 / max(1, len(labels))
    entries = [
        FieldEntry(
            label=label,
            weight=weight,
            scale_range=_scale_for(label, assets),
        )
        for label in labels
    ]
    return BakedScatterField(
        region_kind=region_kind,
        config=_field_config(
            center,
            radius,
            _seed_from_id(region.feature.osm_id, 0xB000 + idx),
            entries,
            density,
            max(1, int(radius * radius * density)),
            min_spacing,
        ),
    )


def bake_scatter_field_meshes(
    ctx: PlacementContext,
    region: SemanticRegion,
    field: BakedScatterField,
) -> list[PlacedMesh]:
    return claim(ctx, _scatter_field_proposals(ctx, region, field))


def _scatter_field_proposals(
    ctx: PlacementContext,
    region: SemanticRegion,
    field: BakedScatterField,
) -> Iterator[Proposal]:
    """A mesh per entry of `field`, on alternating sides of its center."""
    field_yaw = 0.0
    if field.config.spawn_types:
        yaw_range = field.config.spawn_types[0].yaw_range
        if yaw_range is not None:
            field_yaw = float(yaw_range[0])
    tangent = np.array(
        [math.cos(field_yaw), math.sin(field_yaw)], dtype=np.float64
    )
    normal = np.array([-tangent[1], tangent[0]], dtype=np.float64)
    for idx, entry in enumerate(field.config.spawn_types):
        rng = np.random.default_rng(
            _seed_from_id(field.config.seed, 0x500 + idx)
        )
        side = -1.0 if idx % 2 else 1.0
        offset = normal * (field.config.radius * 0.72 * side)
        jitter = tangent * float(rng.uniform(-1.5, 1.5))
        center = field.config.center + offset + jitter
        if region.ring is not None and not ctx.region.inside(center, region)[0]:
            center = field.config.center - offset + jitter
        if region.ring is not None and not ctx.region.inside(center, region)[0]:
            continue
        scale_range = entry.scale_range or _scale_for(
            entry.label, ctx.cfg.theme_library.assets
        )
        mesh = PlacedMesh(
            label=entry.label,
            center=np.array([center[0], center[1]], dtype=np.float64),
            size_scale=float(rng.uniform(*scale_range)),
            yaw=float(rng.uniform(*(entry.yaw_range or (0.0, 2.0 * math.pi)))),
        )
        yield Proposal(mesh, region, clear=True)


def bake_scatter_fields(
    ctx: PlacementContext,
    region: SemanticRegion,
    fields: list[BakedScatterField],
) -> list[PlacedMesh]:
    meshes: list[PlacedMesh] = []
    for scatter_field in fields:
        if ctx.claims.full:
            break
        meshes.extend(bake_scatter_field_meshes(ctx, region, scatter_field))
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


def _nudge_inside_region(
    region: SemanticRegion,
    point: np.ndarray,
    yaw: float,
    distance: float,
) -> np.ndarray:
    if region.ring is None or distance <= 0.0:
        return point
    normal = np.array([-math.sin(yaw), math.cos(yaw)], dtype=np.float64)
    candidates = (
        point + normal * distance,
        point - normal * distance,
    )
    for candidate in candidates:
        if _points_in_polygon(candidate.reshape(1, 2), region.ring)[0]:
            return candidate
    return point


class BoundaryBandPolicy(PlacementPolicy):
    def __init__(self, region_kind: str):
        self.region_kind = region_kind

    def apply(self, ctx: PlacementPolicyContext) -> PlacementContribution:
        # Themes are app content; a band the app gives no theme stays bare.
        if (
            self.region_kind
            not in ctx.placement.cfg.theme_library.boundary_themes
        ):
            return PlacementContribution()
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
        baked_fields: list[BakedScatterField] = []
        for idx, (point, yaw) in enumerate(samples):
            if ctx.placement.region.exclude_all(
                point.reshape(1, 2), ignore_region=ctx.semantic
            )[0]:
                continue
            labels = tuple(
                dict.fromkeys((*theme.field_labels, *theme.baked_field_labels))
            )
            field = boundary_baked_scatter_field(
                ctx.semantic,
                point,
                "residential_edge",
                idx,
                labels,
                radius=theme.radius,
                density=theme.density,
                min_spacing=theme.min_spacing,
                assets=ctx.placement.cfg.theme_library.assets,
            )
            for entry in field.config.spawn_types:
                entry.yaw_range = entry.yaw_range or (yaw, yaw)
            baked_fields.append(field)
            if len(baked_fields) >= theme.max_count:
                break

        def edge() -> Iterator[Proposal]:
            for idx, (point, yaw) in enumerate(samples):
                if ctx.placement.region.exclude_all(
                    point.reshape(1, 2), ignore_region=ctx.semantic
                )[0]:
                    continue
                label = theme.mesh_labels[idx % len(theme.mesh_labels)]
                mesh = boundary_mesh(label, point, yaw, theme.mesh_scale)
                footprint = mesh_footprint(mesh, cfg=ctx.placement.cfg)
                inset = (
                    float(footprint.box_size[1]) * 0.5 + 0.05
                    if footprint.box_size is not None
                    else footprint.radius
                )
                mesh.center = _nudge_inside_region(
                    ctx.semantic, point, yaw, inset
                )
                yield Proposal(mesh)

        boundary_meshes = claim(ctx.placement, edge(), limit=theme.max_count)
        baked_meshes = bake_scatter_fields(
            ctx.placement, ctx.semantic, baked_fields
        )
        # Keep boundary foliage visible under low mesh budgets without pushing
        # structural fence/hedge markers completely past the global cap.
        priority_tree_count = min(4, len(baked_meshes))
        return PlacementContribution(
            meshes=[
                *baked_meshes[:priority_tree_count],
                *boundary_meshes,
                *baked_meshes[priority_tree_count:],
            ],
            baked_scatter_fields=baked_fields,
        )

    def _water(self, ctx: PlacementPolicyContext) -> PlacementContribution:
        samples = _sample_boundary_with_yaw(ctx.semantic)
        theme = ctx.placement.cfg.theme_library.boundary_themes[
            self.region_kind
        ]
        labels = theme.mesh_labels
        meshes = claim(
            ctx.placement,
            (
                Proposal(
                    boundary_mesh(
                        labels[idx % len(labels)], point, yaw, theme.mesh_scale
                    )
                )
                for idx, (point, yaw) in enumerate(samples)
            ),
            limit=theme.max_count,
        )
        fields = [
            boundary_baked_scatter_field(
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
        return PlacementContribution(meshes=meshes, baked_scatter_fields=fields)

    def _road(self, ctx: PlacementPolicyContext) -> PlacementContribution:
        centers = self._shoulder_centers(ctx.placement, ctx.semantic)
        theme = ctx.placement.cfg.theme_library.boundary_themes[
            self.region_kind
        ]
        labels = theme.mesh_labels
        meshes = claim(
            ctx.placement,
            [
                Proposal(
                    boundary_mesh(
                        labels[(idx + step) % len(labels)],
                        center,
                        yaw,
                        theme.mesh_scale,
                    )
                )
                for idx, step, center, yaw in centers
            ],
        )
        fields = [
            boundary_baked_scatter_field(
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
        return PlacementContribution(meshes=meshes, baked_scatter_fields=fields)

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
                if ctx.region.exclude_all(center.reshape(1, 2))[0]:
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
    "OpenGapPolicy",
    "PlacementContribution",
    "PlacementPolicy",
    "PlacementPolicyContext",
    "Proposal",
    "bake_scatter_field_meshes",
    "bake_scatter_fields",
    "claim",
]

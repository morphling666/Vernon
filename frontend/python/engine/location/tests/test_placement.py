import importlib
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np
from engine.location.local_frame import EARTH_RADIUS_M, LocalFrame
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement import (
    GENERIC_REGION,
    LAYER_KIND_DIRT,
    LAYER_KIND_GRASS,
    LAYER_KIND_PAVEMENT,
    LAYER_KIND_SAND,
    LAYER_KIND_WATER,
    TERRAIN_LAYER_NUM,
    TRANSITION_PARK_ROAD,
    AnchorClusterPolicy,
    BakedScatterField,
    BoundaryBandPolicy,
    FieldConfig,
    FieldEntry,
    FieldShape,
    OpenGapPolicy,
    OpenGapTheme,
    PlacedMesh,
    PlacementConfig,
    PlacementContext,
    PlacementContribution,
    PlacementPolicy,
    PlacementPolicyContext,
    RegionMap,
    RuntimeSpawnField,
    SemanticKind,
    SemanticRegion,
    _build_layer_weight_tile,
    build_tile_data,
    builtin_rules,
    footprints_overlap,
    mesh_footprint,
    rasterize_region_layer_details,
    rasterize_region_layers,
    scatter_region,
    tile_local_bounds,
)
from engine.location.placement.footprint import (
    MeshFootprint,
    MeshFootprintSpec,
    _box_corners,
    can_place_mesh,
    register_mesh,
)
from engine.location.placement.occupancy import Occupancy
from engine.location.placement.policies import Proposal, claim
from engine.location.placement.roads import ROAD_ARCHETYPE
from engine.location.testing import content_config

_ANCHOR = GlobalPosition(30.0, 120.0, 0.0)
_FRAME = LocalFrame(_ANCHOR, EARTH_RADIUS_M)
_TILE_BOUNDS = (
    np.array([-40.0, -40.0], dtype=np.float64),
    np.array([220.0, 220.0], dtype=np.float64),
)
_scatter_region_impl = scatter_region
_ProductionRegionMap = RegionMap
_RULES = builtin_rules()
# Read-only: footprint lookups only.
_CFG = content_config()


def _default_clip_bounds(features, frame):
    region = RegionMap(features, frame)
    parts: list[np.ndarray] = []
    for semantic in region.semantic_regions:
        if semantic.kind == GENERIC_REGION:
            continue
        if semantic.ring is not None:
            parts.append(semantic.ring)
        if semantic.line is not None:
            parts.append(semantic.line)
    if not parts:
        return _TILE_BOUNDS
    points = np.vstack(parts)
    min_xy = points.min(axis=0)
    max_xy = points.max(axis=0)
    degenerate = (max_xy - min_xy) < 1.0
    min_xy = min_xy.copy()
    max_xy = max_xy.copy()
    min_xy[degenerate] -= 1.0
    max_xy[degenerate] += 1.0
    return (min_xy, max_xy)


def _generic_region_from_bounds(bounds):
    min_xy, max_xy = bounds
    return SemanticRegion(
        GENERIC_REGION,
        GISFeature(
            GENERIC_REGION,
            "synthetic",
            0,
            {},
            "polygon",
            [],
        ),
        ring=np.array(
            [
                [min_xy[0], min_xy[1]],
                [min_xy[0], max_xy[1]],
                [max_xy[0], max_xy[1]],
                [max_xy[0], min_xy[1]],
                [min_xy[0], min_xy[1]],
            ],
            dtype=np.float64,
        ),
    )


def RegionMap(
    features, frame, cfg=None, *, clip_bounds=None, generic_region=None
):
    if generic_region is None:
        generic_region = _generic_region_from_bounds(
            clip_bounds or _TILE_BOUNDS
        )
    return _ProductionRegionMap(
        features, frame, generic_region, cfg or content_config()
    )


def scatter_region(
    features,
    frame,
    cfg=None,
    *,
    clip_bounds=None,
):
    bounds = clip_bounds or _default_clip_bounds(features, frame)
    generic_region = _generic_region_from_bounds(bounds)
    return _scatter_region_impl(
        features,
        frame,
        cfg or content_config(),
        generic_region=generic_region,
    )


def _local_to_lonlat(east_m: float, north_m: float) -> tuple[float, float]:
    lat, lon = _FRAME.to_latlon([[east_m, north_m]])[0]
    return (float(lat), float(lon))


def _square_polygon(kind, osm_id, tags, e0, n0, e1, n1, geom="polygon"):
    corners = [(e0, n0), (e0, n1), (e1, n1), (e1, n0), (e0, n0)]
    coords = [_local_to_lonlat(e, n) for e, n in corners]
    return GISFeature(kind, "way", osm_id, tags, geom, coords)


def _line(kind, osm_id, tags, pts):
    coords = [_local_to_lonlat(e, n) for e, n in pts]
    return GISFeature(kind, "way", osm_id, tags, "line", coords)


def _centers(result) -> np.ndarray:
    """Centers of every site placed off the roads, the road sites aside."""
    placed = [m for m in result.meshes if m.archetype != ROAD_ARCHETYPE]
    if not placed:
        return np.zeros((0, 2))
    return np.array([[m.center[0], m.center[1]] for m in placed])


def _runtime_field(
    category: str,
    region_kind: str,
    label: str,
    *,
    weight: float = 1.0,
) -> RuntimeSpawnField:
    return RuntimeSpawnField(
        category=category,
        region_kind=region_kind,
        config=FieldConfig(
            shape=FieldShape(
                points=np.zeros((1, 2), dtype=np.float64),
                radius=1.0,
            ),
            seed=0,
            spawn_types=[FieldEntry(label=label, weight=weight)],
            density=1.0,
        ),
    )


_SCATTER_LABELS = {
    "tree",
    "plant",
    "tree_large_round_a",
    "tree_large_pine_b",
    "tree_small_sapling_c",
    "rock_small_a",
    "rock_medium_b",
    "rock_stack_c",
    "flower_red_single",
    "flower_yellow_single",
    "flower_blue_single",
    "grass_patch_a",
    "grass_patch_b",
    "wooden_bench",
    "lamp_round_top",
    "wooden_direction_sign",
    "low_fence_segment",
    "hedge_segment",
    "reeds_cluster",
    "creature_nest",
    "friendly_ruin_arch",
    "glow_crystal_cluster",
    "small_portal_stone",
}


def _labels(result) -> set[str]:
    return {m.label for m in result.meshes}


def _scatter_centers(result) -> np.ndarray:
    """Centers of the ambient vegetation scatter only (no heroes/buildings)."""
    pts = [
        [m.center[0], m.center[1]]
        for m in result.meshes
        if m.label in _SCATTER_LABELS
    ]
    return np.array(pts) if pts else np.zeros((0, 2))


def _assert_no_footprint_overlap(testcase, meshes):
    footprints = [mesh_footprint(mesh, cfg=_CFG) for mesh in meshes]
    for i, first in enumerate(footprints):
        for second in footprints[i + 1 :]:
            testcase.assertFalse(
                footprints_overlap(first, second),
                f"{first.label} overlaps {second.label}",
            )


def _assert_footprints_inside_bounds(testcase, meshes, bounds):
    # As can_place_mesh keeps them: a box by its corners, a disc by its radius.
    min_xy, max_xy = bounds
    for mesh in meshes:
        footprint = mesh_footprint(mesh, cfg=_CFG)
        if footprint.box_size is not None:
            corners = _box_corners(footprint)
            lo, hi = corners.min(axis=0), corners.max(axis=0)
        else:
            lo = footprint.center - footprint.radius
            hi = footprint.center + footprint.radius
        testcase.assertGreaterEqual(lo[0], min_xy[0], mesh.label)
        testcase.assertGreaterEqual(lo[1], min_xy[1], mesh.label)
        testcase.assertLessEqual(hi[0], max_xy[0], mesh.label)
        testcase.assertLessEqual(hi[1], max_xy[1], mesh.label)


class ScatterRegionTest(unittest.TestCase):
    def test_meshes_land_inside_the_plantable_polygon(self):
        forest = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 100.0, 100.0
        )

        result = scatter_region([forest], _FRAME)
        centers = _centers(result)

        self.assertGreater(centers.shape[0], 0)
        self.assertTrue(np.all(centers[:, 0] >= -1.0))
        self.assertTrue(np.all(centers[:, 0] <= 101.0))
        self.assertTrue(np.all(centers[:, 1] >= -1.0))
        self.assertTrue(np.all(centers[:, 1] <= 101.0))

    def test_no_mesh_is_placed_on_a_road_corridor(self):
        forest = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 100.0, 100.0
        )
        # Horizontal residential road (6 m wide) at north = 50.
        road = _line(
            "road", 2, {"highway": "residential"}, [(0.0, 50.0), (100.0, 50.0)]
        )

        result = scatter_region([forest, road], _FRAME)
        centers = _centers(result)

        self.assertGreater(centers.shape[0], 0)
        # Half width 3 m + 2 m sidewalk + default safety margin 1.5 m = 6.5 m
        # clearance.
        dist_to_road = np.abs(centers[:, 1] - 50.0)
        self.assertTrue(np.all(dist_to_road > 6.0))

    def test_no_mesh_is_placed_inside_a_building(self):
        forest = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 100.0, 100.0
        )
        building = _square_polygon(
            "building", 2, {"building": "yes"}, 20.0, 20.0, 40.0, 40.0
        )

        result = scatter_region([forest, building], _FRAME)
        # Only the vegetation scatter must avoid the footprint; the building's
        # own box mesh legitimately sits on it.
        centers = _scatter_centers(result)

        inside_building = (
            (centers[:, 0] > 20.0)
            & (centers[:, 0] < 40.0)
            & (centers[:, 1] > 20.0)
            & (centers[:, 1] < 40.0)
        )
        self.assertFalse(np.any(inside_building))

    def test_plantable_region_bakes_vegetation_meshes(self):
        meadow = _square_polygon(
            "landuse", 101, {"landuse": "meadow"}, 0.0, 0.0, 100.0, 60.0
        )

        result = scatter_region([meadow], _FRAME)

        labels = {mesh.label for mesh in result.meshes}
        self.assertEqual(result.spawn_fields, [])
        self.assertTrue(labels)
        self.assertNotIn("tree", labels)
        self.assertNotIn("plant", labels)

    def test_water_boundary_bakes_bank_meshes(self):
        water = _square_polygon(
            "natural",
            102,
            {"natural": "water"},
            0.0,
            0.0,
            80.0,
            40.0,
        )

        result = scatter_region([water], _FRAME)

        labels = {mesh.label for mesh in result.meshes}
        self.assertEqual(result.spawn_fields, [])
        self.assertTrue(
            {"reeds_cluster", "rock_small_a", "rock_stack_c"} & labels
        )

    def test_residential_edge_bakes_tree_meshes_and_groundcover(
        self,
    ):
        residential = _square_polygon(
            "landuse",
            103,
            {"landuse": "residential"},
            0.0,
            0.0,
            80.0,
            40.0,
        )

        result = scatter_region([residential], _FRAME)
        region = RegionMap([residential], _FRAME)
        semantic = next(
            item
            for item in region.semantic_regions
            if item.kind == SemanticKind.RESIDENTIAL
        )
        meshes, _ = _RULES.boundary[SemanticKind.RESIDENTIAL].place(
            PlacementContext(region, content_config()),
            semantic,
        )
        labels = {mesh.label for mesh in result.meshes}

        # Fences and hedges run along house lots, not loose on the edge.
        self.assertFalse({"hedge_segment", "low_fence_segment"} & labels)
        self.assertTrue({"tree_large_round_a", "tree_large_pine_b"} & labels)
        self.assertTrue({"grass_patch_b", "flower_yellow_single"} & labels)
        self.assertEqual(result.spawn_fields, [])
        self.assertTrue(
            {
                "tree_large_round_a",
                "tree_large_pine_b",
            }
            & {mesh.label for mesh in meshes}
        )

    def test_low_budget_residential_keeps_boundary_tree_meshes(self):
        residential = _square_polygon(
            "landuse",
            103,
            {"landuse": "residential"},
            0.0,
            0.0,
            80.0,
            40.0,
        )
        cfg = content_config(max_region_meshes=20, max_fill_meshes=0)

        result = scatter_region([residential], _FRAME, cfg)
        tree_count = sum(
            mesh.label in {"tree_large_round_a", "tree_large_pine_b"}
            for mesh in result.meshes
        )

        self.assertGreaterEqual(tree_count, 4)

    def test_mesh_budget_reaches_later_semantic_regions(self):
        big_first = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 200.0, 200.0
        )
        small_later = _square_polygon(
            "landuse", 2, {"landuse": "forest"}, 300.0, 0.0, 340.0, 40.0
        )
        cfg = content_config(max_region_meshes=20, max_fill_meshes=0)

        result = scatter_region([big_first, small_later], _FRAME, cfg)
        centers = _scatter_centers(result)

        in_small = (
            (centers[:, 0] >= 300.0)
            & (centers[:, 0] <= 340.0)
            & (centers[:, 1] >= 0.0)
            & (centers[:, 1] <= 40.0)
        )
        self.assertTrue(np.any(in_small))

    def test_park_scatter_places_a_centroid_focal_anchor(self):
        park = _square_polygon(
            "leisure", 7, {"leisure": "park"}, 0.0, 0.0, 100.0, 100.0
        )
        cfg = content_config(max_region_meshes=31, max_fill_meshes=0)

        result = scatter_region([park], _FRAME, cfg)
        centers = _scatter_centers(result)
        centroid = np.array([50.0, 50.0])
        focal_centers = np.array(
            [
                [mesh.center[0], mesh.center[1]]
                for mesh in result.meshes
                if mesh.label in {"tree_large_round_a", "tree_large_pine_b"}
            ]
        )
        distance_to_focal = np.linalg.norm(focal_centers - centroid, axis=1)

        self.assertGreaterEqual(centers.shape[0], 9)
        self.assertLessEqual(distance_to_focal.min(), 1.0)

    def test_building_region_emits_building_mesh_without_vegetation(self):
        building = _square_polygon(
            "building", 2, {"building": "yes"}, 0.0, 0.0, 50.0, 50.0
        )

        result = scatter_region([building], _FRAME)

        # Buildings own their own mesh placement and still block vegetation.
        self.assertEqual(_scatter_centers(result).shape[0], 0)
        building_meshes = [m for m in result.meshes if m.label == "building"]
        self.assertEqual(len(building_meshes), 1)

    def test_large_city_landuse_has_many_scenic_anchor_groups(self):
        residential = _square_polygon(
            "landuse",
            188,
            {"landuse": "residential"},
            0.0,
            0.0,
            420.0,
            420.0,
        )

        result = scatter_region([residential], _FRAME)
        scenic_labels = {
            "tree_large_round_a",
            "tree_large_pine_b",
            "simple_cottage",
            "friendly_ruin_arch",
            "glow_crystal_cluster",
            "small_portal_stone",
            "rock_stack_c",
            "wooden_bench",
        }
        scenic_meshes = [
            mesh for mesh in result.meshes if mesh.label in scenic_labels
        ]

        self.assertGreaterEqual(len(scenic_meshes), 72)
        self.assertGreaterEqual(len({mesh.label for mesh in scenic_meshes}), 6)

    def test_narrow_residential_region_still_gets_many_anchor_groups(self):
        residential = _square_polygon(
            "landuse",
            301,
            {"landuse": "residential"},
            0.0,
            0.0,
            60.0,
            420.0,
        )

        result = scatter_region([residential], _FRAME)
        scenic_labels = {
            "tree_large_round_a",
            "tree_large_pine_b",
            "simple_cottage",
            "friendly_ruin_arch",
            "glow_crystal_cluster",
            "small_portal_stone",
            "rock_stack_c",
            "wooden_bench",
        }
        scenic_meshes = [
            mesh for mesh in result.meshes if mesh.label in scenic_labels
        ]
        y_bands = {int(mesh.center[1] // 70.0) for mesh in scenic_meshes}

        self.assertGreaterEqual(len(scenic_meshes), 24)
        self.assertGreaterEqual(len(y_bands), 4)

    def test_boundary_segment_mesh_yaw_follows_source_segment(self):
        residential = _square_polygon(
            "landuse",
            189,
            {"landuse": "residential"},
            0.0,
            0.0,
            220.0,
            30.0,
        )
        region = RegionMap([residential], _FRAME)
        semantic = next(
            r
            for r in region.semantic_regions
            if r.kind == SemanticKind.RESIDENTIAL
        )
        rule = _RULES.boundary[SemanticKind.RESIDENTIAL]
        # A fenced edge: the default residential edge runs no segment meshes.
        fenced = _write(
            "boundary_themes:\n"
            "  residential_edge:\n"
            "    mesh_labels: [low_fence_segment, hedge_segment]\n"
            "    field_labels: [grass_patch_b]\n",
            ".yaml",
        )
        ctx = PlacementContext(region, content_config(theme_path=fenced))

        meshes, _ = rule.place(ctx, semantic)
        horizontal_edge_meshes = [
            mesh
            for mesh in meshes
            if 40.0 <= mesh.center[0] <= 180.0
            and (
                abs(mesh.center[1]) <= 1.0 or abs(mesh.center[1] - 30.0) <= 1.0
            )
        ]

        self.assertGreater(len(horizontal_edge_meshes), 0)
        for mesh in horizontal_edge_meshes:
            self.assertAlmostEqual(abs(math.sin(mesh.yaw)), 0.0, places=6)

    def test_park_road_transition_emits_pretty_edge_assets(self):
        park = _square_polygon(
            "leisure", 21, {"leisure": "park"}, 0.0, 0.0, 40.0, 100.0
        )
        road = _line(
            "road",
            22,
            {"highway": "residential"},
            [(60.0, 0.0), (60.0, 100.0)],
        )

        result = scatter_region([park, road], _FRAME)
        labels = _labels(result)

        self.assertTrue(
            {
                "wooden_bench",
                "lamp_round_top",
                "wooden_direction_sign",
                "low_fence_segment",
                "grass_patch_b",
                "rock_stack_c",
            }
            & labels
        )

    def test_low_mesh_budget_prioritizes_gis_regions_before_generic_gap(self):
        water = _square_polygon(
            "natural",
            402,
            {"natural": "water"},
            0.0,
            0.0,
            40.0,
            160.0,
        )
        residential = _square_polygon(
            "landuse",
            403,
            {"landuse": "residential"},
            100.0,
            0.0,
            180.0,
            160.0,
        )
        cfg = content_config(max_region_meshes=12, max_fill_meshes=0)

        result = scatter_region([water, residential], _FRAME, cfg)
        gap_meshes = [
            mesh for mesh in result.meshes if 50.0 < mesh.center[0] < 90.0
        ]

        residential_meshes = [
            mesh
            for mesh in result.meshes
            if 100.0 <= mesh.center[0] <= 180.0
            and 0.0 <= mesh.center[1] <= 160.0
        ]

        self.assertEqual(len(result.meshes), cfg.max_region_meshes)
        self.assertGreater(len(residential_meshes), 0)
        self.assertGreater(len(residential_meshes), len(gap_meshes))

    def test_generic_gap_budget_cannot_starve_residential_boundary_trees(self):
        water = _square_polygon(
            "natural",
            4102,
            {"natural": "water"},
            0.0,
            0.0,
            120.0,
            180.0,
        )
        residential = _square_polygon(
            "landuse",
            4103,
            {"landuse": "residential"},
            180.0,
            0.0,
            300.0,
            180.0,
        )
        cfg = content_config(max_region_meshes=48, max_fill_meshes=48)

        result = scatter_region([water, residential], _FRAME, cfg)
        boundary_tree_count = sum(
            mesh.label in {"tree_large_round_a", "tree_large_pine_b"}
            for mesh in result.meshes
        )

        self.assertLessEqual(
            len(result.meshes), cfg.max_region_meshes + cfg.max_fill_meshes
        )
        self.assertGreaterEqual(boundary_tree_count, 4)

    def test_generic_fill_rule_cannot_skip_residential_boundary_phase(self):
        from engine.location.rules import boundry_rule, region_rule

        class GenericFloodRule(region_rule.RegionRule):
            def place(self, ctx, region, budget=None):
                count = int(budget or 0)
                meshes = [
                    PlacedMesh(
                        label="grass_patch_b",
                        center=np.array(
                            [-30.0 + (idx % 10) * 6.0, -30.0 + idx // 10],
                            dtype=np.float64,
                        ),
                        size_scale=0.55,
                        yaw=0.0,
                    )
                    for idx in range(count)
                ]
                return meshes, []

        class BoundarySentinelRule(boundry_rule.BoundaryRule):
            def place(self, ctx, region):
                return [
                    PlacedMesh(
                        label="boundary_sentinel",
                        center=np.array([5.0, 5.0], dtype=np.float64),
                        size_scale=1.0,
                        yaw=0.0,
                    )
                ], []

        residential = _square_polygon(
            "landuse",
            4104,
            {"landuse": "residential"},
            0.0,
            0.0,
            80.0,
            40.0,
        )
        cfg = content_config(max_region_meshes=24, max_fill_meshes=24)
        cfg.rules = cfg.rules.with_region(
            GENERIC_REGION, GenericFloodRule()
        ).with_boundary(SemanticKind.RESIDENTIAL, BoundarySentinelRule())

        result = scatter_region([residential], _FRAME, cfg)
        default = scatter_region([residential], _FRAME)

        self.assertNotIn(
            "boundary_sentinel", {mesh.label for mesh in default.meshes}
        )
        labels = [mesh.label for mesh in result.meshes]
        self.assertLessEqual(
            len(result.meshes), cfg.max_region_meshes + cfg.max_fill_meshes
        )
        self.assertIn("boundary_sentinel", labels)

    def test_region_and_fill_mesh_budgets_are_independent(self):
        from engine.location.rules import region_rule

        class FloodRule(region_rule.RegionRule):
            def __init__(self, label: str):
                super().__init__()
                self.label = label

            def place(self, ctx, region, budget=None):
                count = int(budget or 0)
                return [
                    PlacedMesh(
                        label=self.label,
                        center=np.array(
                            [float(idx), float(idx)], dtype=np.float64
                        ),
                        size_scale=0.2,
                        yaw=0.0,
                    )
                    for idx in range(count)
                ], []

        residential = _square_polygon(
            "landuse",
            4105,
            {"landuse": "residential"},
            0.0,
            0.0,
            80.0,
            40.0,
        )
        cfg = content_config(
            max_region_meshes=3,
            max_fill_meshes=4,
        )
        cfg.rules = cfg.rules.with_region(
            SemanticKind.RESIDENTIAL, FloodRule("region_budget_mesh")
        ).with_region(GENERIC_REGION, FloodRule("fill_budget_mesh"))

        result = scatter_region([residential], _FRAME, cfg)

        labels = [mesh.label for mesh in result.meshes]
        self.assertEqual(labels.count("region_budget_mesh"), 3)
        self.assertEqual(labels.count("fill_budget_mesh"), 4)

    def test_generic_region_fills_wide_unlabeled_gap(self):
        water = _square_polygon(
            "natural",
            502,
            {"natural": "water"},
            0.0,
            0.0,
            40.0,
            180.0,
        )
        residential = _square_polygon(
            "landuse",
            503,
            {"landuse": "residential"},
            420.0,
            0.0,
            520.0,
            180.0,
        )

        result = scatter_region([water, residential], _FRAME)
        gap_meshes = [
            mesh for mesh in result.meshes if 70.0 < mesh.center[0] < 390.0
        ]
        gap_labels = {mesh.label for mesh in gap_meshes}

        self.assertGreaterEqual(len(gap_meshes), 32)
        self.assertTrue(
            {
                "wooden_bench",
                "tree_large_round_a",
                "rock_stack_c",
                "glow_crystal_cluster",
            }
            & gap_labels
        )

    def test_generic_region_applies_gap_and_anchor_cluster_policies(self):
        asset_path = _write(
            (
                "assets:\n"
                "  generic_dual_anchor:\n"
                "    scale_range: [1.0, 1.0]\n"
                "    footprint: none\n"
                "  generic_dual_support:\n"
                "    scale_range: [0.5, 0.5]\n"
                "    footprint: none\n"
                "  generic_dual_signature:\n"
                "    scale_range: [0.75, 0.75]\n"
                "    footprint: none\n"
                "  generic_dual_field:\n"
                "    scale_range: [0.25, 0.25]\n"
                "    footprint: none\n"
            ),
            ".yaml",
        )
        theme_path = _write(
            (
                "themes:\n"
                "  generic_dual_theme:\n"
                "    output: static\n"
                "    focal_labels: [generic_dual_anchor]\n"
                "    support_labels: [generic_dual_support]\n"
                "    signature_labels: [generic_dual_signature]\n"
                "    field_labels: [generic_dual_field]\n"
                "    anchor_radius_range: [4.0, 8.0]\n"
                "    support_radius_range: [2.0, 4.0]\n"
                "region_theme_pools:\n"
                "  generic_landuse: [generic_dual_theme]\n"
            ),
            ".yaml",
        )
        cfg = content_config(asset_path=asset_path, theme_path=theme_path)
        water = _square_polygon(
            "natural",
            602,
            {"natural": "water"},
            0.0,
            0.0,
            40.0,
            160.0,
        )
        residential = _square_polygon(
            "landuse",
            603,
            {"landuse": "residential"},
            100.0,
            0.0,
            180.0,
            160.0,
        )

        result = scatter_region(
            [water, residential],
            _FRAME,
            cfg,
            clip_bounds=_TILE_BOUNDS,
        )
        labels = _labels(result)
        gap_meshes = [
            mesh for mesh in result.meshes if 50.0 < mesh.center[0] < 90.0
        ]

        self.assertEqual(result.spawn_fields, [])
        self.assertGreaterEqual(len(gap_meshes), 8)
        self.assertTrue(
            {
                "reeds_cluster",
                "rock_stack_c",
                "grass_patch_b",
                "flower_blue_single",
            }
            & {mesh.label for mesh in gap_meshes}
        )
        self.assertIn("generic_dual_anchor", labels)
        self.assertIn("generic_dual_field", labels)

    def test_generic_anchor_cluster_avoids_existing_gis_regions(self):
        asset_path = _write(
            (
                "assets:\n"
                "  generic_anchor_test:\n"
                "    scale_range: [1.0, 1.0]\n"
                "    footprint: none\n"
                "  generic_support_test:\n"
                "    scale_range: [0.5, 0.5]\n"
                "    footprint: none\n"
                "  generic_signature_test:\n"
                "    scale_range: [0.75, 0.75]\n"
                "    footprint: none\n"
                "  generic_field_test:\n"
                "    scale_range: [0.25, 0.25]\n"
                "    footprint: none\n"
            ),
            ".yaml",
        )
        theme_path = _write(
            (
                "themes:\n"
                "  generic_test_theme:\n"
                "    output: static\n"
                "    focal_labels: [generic_anchor_test]\n"
                "    support_labels: [generic_support_test]\n"
                "    signature_labels: [generic_signature_test]\n"
                "    field_labels: [generic_field_test]\n"
                "    anchor_radius_range: [4.0, 8.0]\n"
                "    support_radius_range: [2.0, 4.0]\n"
                "region_theme_pools:\n"
                "  generic_landuse: [generic_test_theme]\n"
            ),
            ".yaml",
        )
        cfg = content_config(asset_path=asset_path, theme_path=theme_path)
        residential = _square_polygon(
            "landuse",
            604,
            {"landuse": "residential"},
            -20.0,
            -20.0,
            120.0,
            120.0,
        )

        result = scatter_region(
            [residential],
            _FRAME,
            cfg,
            clip_bounds=(
                np.array([-80.0, -80.0], dtype=np.float64),
                np.array([220.0, 220.0], dtype=np.float64),
            ),
        )
        generic_meshes = [
            mesh
            for mesh in result.meshes
            if mesh.label
            in {
                "generic_anchor_test",
                "generic_support_test",
                "generic_signature_test",
                "generic_field_test",
            }
        ]

        self.assertGreater(len(generic_meshes), 0)
        for mesh in generic_meshes:
            self.assertFalse(
                -20.0 <= mesh.center[0] <= 120.0
                and -20.0 <= mesh.center[1] <= 120.0
            )

    def test_scatter_clip_bounds_keeps_mesh_footprints_inside_tile(self):
        residential = _square_polygon(
            "landuse",
            1504,
            {"landuse": "residential"},
            -500.0,
            -500.0,
            500.0,
            500.0,
        )
        bounds = (
            np.array([-40.0, -40.0], dtype=np.float64),
            np.array([40.0, 40.0], dtype=np.float64),
        )

        result = scatter_region([residential], _FRAME, clip_bounds=bounds)

        self.assertGreater(len(result.meshes), 0)
        _assert_footprints_inside_bounds(self, result.meshes, bounds)

    def test_clip_bounds_reject_mesh_footprint_crossing_tile_edge(self):
        region = RegionMap([], _FRAME)
        ctx = PlacementContext(
            region,
            content_config(),
            clip_bounds=(
                np.array([-40.0, -40.0], dtype=np.float64),
                np.array([40.0, 40.0], dtype=np.float64),
            ),
        )
        mesh = PlacedMesh(
            label="tree_large_round_a",
            center=np.array([39.0, 0.0], dtype=np.float64),
            size_scale=1.0,
            yaw=0.0,
        )

        self.assertFalse(can_place_mesh(ctx, mesh))

    def test_clip_polygon_rejects_mesh_inside_aabb_corner_outside_tile(self):
        clip_polygon = np.array(
            [
                [0.0, 1.0],
                [1.0, 0.0],
                [0.0, -1.0],
                [-1.0, 0.0],
                [0.0, 1.0],
            ],
            dtype=np.float64,
        )
        generic_region = SemanticRegion(
            GENERIC_REGION,
            GISFeature(
                GENERIC_REGION,
                "synthetic",
                0,
                {},
                "polygon",
                [],
            ),
            ring=clip_polygon,
        )
        region = RegionMap(
            [],
            _FRAME,
            clip_bounds=(
                np.array([-1.0, -1.0], dtype=np.float64),
                np.array([1.0, 1.0], dtype=np.float64),
            ),
            generic_region=generic_region,
        )
        self.assertEqual(region.regions_of_kind(GENERIC_REGION), [])
        np.testing.assert_array_equal(region.generic_region.ring, clip_polygon)
        ctx = PlacementContext(
            region,
            content_config(),
            clip_bounds=(
                np.array([-1.0, -1.0], dtype=np.float64),
                np.array([1.0, 1.0], dtype=np.float64),
            ),
        )
        mesh = PlacedMesh(
            label="tree_small_sapling_c",
            center=np.array([0.8, 0.8], dtype=np.float64),
            size_scale=1.0,
            yaw=0.0,
        )
        footprint = MeshFootprint(
            label=mesh.label,
            center=mesh.center,
            radius=0.05,
            yaw=0.0,
        )
        inside_mesh = PlacedMesh(
            label="tree_small_sapling_c",
            center=np.array([0.0, 0.0], dtype=np.float64),
            size_scale=1.0,
            yaw=0.0,
        )
        inside_footprint = MeshFootprint(
            label=inside_mesh.label,
            center=inside_mesh.center,
            radius=0.05,
            yaw=0.0,
        )

        self.assertFalse(can_place_mesh(ctx, mesh, footprint))
        self.assertTrue(can_place_mesh(ctx, inside_mesh, inside_footprint))

    def test_clip_bounds_reject_box_footprint_crossing_tile_edge(self):
        region = RegionMap([], _FRAME)
        ctx = PlacementContext(
            region,
            content_config(),
            clip_bounds=(
                np.array([-40.0, -40.0], dtype=np.float64),
                np.array([40.0, 40.0], dtype=np.float64),
            ),
        )
        mesh = PlacedMesh(
            label="simple_cottage",
            center=np.array([38.0, 0.0], dtype=np.float64),
            size_scale=1.0,
            yaw=0.0,
        )

        self.assertFalse(can_place_mesh(ctx, mesh))

    def test_generic_region_rejects_tree_footprint_over_road_buffer(self):
        road = _line(
            "road",
            1505,
            {"highway": "primary"},
            [(0.0, 0.0), (120.0, 0.0)],
        )
        region = RegionMap([road], _FRAME)
        generic = _generic_region_from_bounds(
            (
                np.array([-20.0, -20.0], dtype=np.float64),
                np.array([140.0, 40.0], dtype=np.float64),
            )
        )

        # Primary roads exclude half-width 7 m + safety 1.5 m. The tree center
        # is just outside that line buffer, but its footprint still overlaps it.
        mesh = PlacedMesh(
            label="tree_large_round_a",
            center=np.array([60.0, 10.0], dtype=np.float64),
            size_scale=1.0,
            yaw=0.0,
        )
        placed = claim(
            PlacementContext(region, content_config()),
            [Proposal(mesh, generic, inside=True, clear=True)],
        )

        self.assertEqual(placed, [])

    def test_open_gap_rejects_tree_footprint_over_road_buffer(self):
        road = _line(
            "road",
            1506,
            {"highway": "primary"},
            [(0.0, 0.0), (120.0, 0.0)],
        )
        region = RegionMap([road], _FRAME)
        ctx = PlacementContext(
            region,
            content_config(),
            clip_bounds=(
                np.array([-20.0, -20.0], dtype=np.float64),
                np.array([140.0, 40.0], dtype=np.float64),
            ),
        )
        plan = (
            SimpleNamespace(
                spec=OpenGapTheme(
                    region_kind="road_residential_gap",
                    kind_a="road",
                    kind_b="residential",
                    mesh_labels=("tree_large_round_a",),
                    field_labels=(),
                    mesh_salt=242,
                    field_salt=226,
                ),
                candidates=(
                    (
                        0,
                        np.array([60.0, 10.0], dtype=np.float64),
                        0.0,
                    ),
                ),
            ),
        )

        meshes = OpenGapPolicy()._place_meshes(ctx, 1, plan)

        self.assertEqual(meshes, [])

    def test_pretty_scene_generation_is_deterministic(self):
        residential = _square_polygon(
            "landuse",
            99,
            {"landuse": "residential"},
            0.0,
            0.0,
            180.0,
            180.0,
        )

        a = scatter_region([residential], _FRAME)
        b = scatter_region([residential], _FRAME)

        self.assertEqual(
            [(m.label, tuple(m.center), m.size_scale, m.yaw) for m in a.meshes],
            [(m.label, tuple(m.center), m.size_scale, m.yaw) for m in b.meshes],
        )

    def test_residential_region_has_dense_trees_and_houses_only_on_streets(
        self,
    ):
        residential = _square_polygon(
            "landuse",
            601,
            {"landuse": "residential"},
            0.0,
            0.0,
            160.0,
            160.0,
        )

        result = scatter_region([residential], _FRAME)
        labels = [mesh.label for mesh in result.meshes]
        tree_count = sum(
            label
            in {
                "tree_large_round_a",
                "tree_large_pine_b",
                "tree_small_sapling_c",
            }
            for label in labels
        )

        self.assertGreaterEqual(len(result.meshes), 85)
        self.assertGreaterEqual(tree_count, 8)
        # Houses front streets (lots.py); a polygon with none has no houses.
        houses = [
            mesh for mesh in result.meshes if mesh.archetype == "building"
        ]
        self.assertEqual(len(houses), 0)
        self.assertEqual(labels.count("simple_cottage"), 0)

        street = _line(
            "road",
            602,
            {"highway": "residential"},
            [(-20.0, 80.0), (180.0, 80.0)],
        )
        houses = [
            mesh
            for mesh in scatter_region([residential, street], _FRAME).meshes
            if mesh.archetype == "building"
        ]
        self.assertGreaterEqual(len(houses), 10)

    def test_park_region_has_many_tree_clusters(self):
        park = _square_polygon(
            "leisure",
            602,
            {"leisure": "park"},
            0.0,
            0.0,
            160.0,
            160.0,
        )

        result = scatter_region([park], _FRAME)
        labels = [mesh.label for mesh in result.meshes]
        tree_count = sum(
            label
            in {
                "tree_large_round_a",
                "tree_large_pine_b",
                "tree_small_sapling_c",
            }
            for label in labels
        )

        self.assertGreaterEqual(len(result.meshes), 55)
        self.assertGreaterEqual(tree_count, 12)

    def test_dense_residential_mesh_footprints_do_not_overlap(self):
        residential = _square_polygon(
            "landuse",
            621,
            {"landuse": "residential"},
            0.0,
            0.0,
            180.0,
            180.0,
        )
        building = _square_polygon(
            "building",
            622,
            {"building": "yes"},
            80.0,
            80.0,
            112.0,
            112.0,
        )

        result = scatter_region([residential, building], _FRAME)
        solid_meshes = [
            mesh
            for mesh in result.meshes
            if mesh.label
            not in {
                "flower_red_single",
                "flower_yellow_single",
                "flower_blue_single",
                "grass_patch_a",
                "grass_patch_b",
            }
        ]

        _assert_no_footprint_overlap(self, solid_meshes)

    def test_boundary_meshes_do_not_overlap_region_props(self):
        residential = _square_polygon(
            "landuse",
            631,
            {"landuse": "residential"},
            0.0,
            0.0,
            160.0,
            160.0,
        )

        result = scatter_region([residential], _FRAME)
        boundary_labels = {
            "low_fence_segment",
            "hedge_segment",
        }
        boundary_meshes = [
            mesh for mesh in result.meshes if mesh.label in boundary_labels
        ]
        props = [
            mesh
            for mesh in result.meshes
            if mesh.label
            in {
                "simple_cottage",
                "wooden_bench",
                "tree_large_round_a",
                "tree_large_pine_b",
                "tree_small_sapling_c",
            }
        ]

        for boundary in boundary_meshes:
            boundary_footprint = mesh_footprint(boundary, cfg=_CFG)
            for prop in props:
                self.assertFalse(
                    footprints_overlap(
                        boundary_footprint, mesh_footprint(prop, cfg=_CFG)
                    )
                )

    def test_boundary_baked_scatter_fields_are_python_only_inputs(self):
        residential = _square_polygon(
            "landuse",
            632,
            {"landuse": "residential"},
            0.0,
            0.0,
            120.0,
            120.0,
        )
        region = RegionMap([residential], _FRAME)
        semantic = next(
            item
            for item in region.semantic_regions
            if item.kind == SemanticKind.RESIDENTIAL
        )
        ctx = PlacementContext(region, content_config())

        contribution = BoundaryBandPolicy("residential_edge").apply(
            PlacementPolicyContext(ctx, semantic)
        )

        self.assertEqual(contribution.spawn_fields, [])
        self.assertTrue(contribution.baked_scatter_fields)
        self.assertIsInstance(
            contribution.baked_scatter_fields[0], BakedScatterField
        )
        baked_labels = {
            entry.label
            for field in contribution.baked_scatter_fields
            for entry in field.config.spawn_types
        }
        self.assertTrue(baked_labels)

        rule_region = RegionMap([residential], _FRAME)
        rule_semantic = next(
            item
            for item in rule_region.semantic_regions
            if item.kind == SemanticKind.RESIDENTIAL
        )
        meshes, runtime_fields = _RULES.boundary[
            SemanticKind.RESIDENTIAL
        ].place(
            PlacementContext(rule_region, content_config()),
            rule_semantic,
        )

        self.assertEqual(runtime_fields, [])
        self.assertTrue(baked_labels & {mesh.label for mesh in meshes})
        self.assertTrue(
            {"tree_large_round_a", "tree_large_pine_b"}
            & {mesh.label for mesh in meshes}
        )

    def test_generic_transition_mesh_footprints_do_not_overlap(self):
        water = _square_polygon(
            "natural",
            641,
            {"natural": "water"},
            0.0,
            0.0,
            40.0,
            180.0,
        )
        residential = _square_polygon(
            "landuse",
            642,
            {"landuse": "residential"},
            180.0,
            0.0,
            280.0,
            180.0,
        )

        result = scatter_region([water, residential], _FRAME)
        gap_meshes = [
            mesh for mesh in result.meshes if 50.0 < mesh.center[0] < 170.0
        ]

        self.assertGreater(len(gap_meshes), 0)
        _assert_no_footprint_overlap(self, gap_meshes)

    def test_generic_gap_footprints_stay_inside_clip_bounds(self):
        water = _square_polygon(
            "natural",
            1641,
            {"natural": "water"},
            -500.0,
            -500.0,
            -120.0,
            500.0,
        )
        residential = _square_polygon(
            "landuse",
            1642,
            {"landuse": "residential"},
            120.0,
            -500.0,
            500.0,
            500.0,
        )
        bounds = (
            np.array([-80.0, -80.0], dtype=np.float64),
            np.array([80.0, 80.0], dtype=np.float64),
        )

        result = scatter_region(
            [water, residential], _FRAME, clip_bounds=bounds
        )

        self.assertGreater(len(result.meshes), 0)
        _assert_footprints_inside_bounds(self, result.meshes, bounds)


class RasterizeRegionLayersTest(unittest.TestCase):
    def test_cells_get_grass_road_and_dirt_by_priority(self):
        forest = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 100.0, 100.0
        )
        road = _line(
            "road", 2, {"highway": "primary"}, [(0.0, 50.0), (100.0, 50.0)]
        )
        region = RegionMap([forest, road], _FRAME)

        cells = np.array(
            [
                [50.0, 20.0],  # inside forest, off road -> grass
                [50.0, 50.0],  # on the road -> pavement (wins over grass)
                [200.0, 200.0],  # outside everything -> dirt default
            ]
        )
        kinds = rasterize_region_layers(region, cells)

        self.assertEqual(kinds[0], LAYER_KIND_GRASS)
        self.assertEqual(kinds[1], LAYER_KIND_PAVEMENT)
        self.assertEqual(kinds[2], LAYER_KIND_DIRT)

    def test_water_line_cells_are_water(self):
        stream = _line(
            "water",
            3,
            {"waterway": "stream"},
            [(0.0, 0.0), (100.0, 0.0)],
        )
        region = RegionMap([stream], _FRAME)

        cells = np.array([[50.0, 1.0], [50.0, 10.0]])
        kinds = rasterize_region_layers(region, cells)

        self.assertEqual(kinds[0], LAYER_KIND_WATER)
        self.assertEqual(kinds[1], LAYER_KIND_DIRT)

    def test_unlabeled_gap_between_park_and_road_becomes_transition(self):
        park = _square_polygon(
            "leisure", 1, {"leisure": "park"}, 0.0, 0.0, 40.0, 100.0
        )
        road = _line(
            "road",
            2,
            {"highway": "residential"},
            [(60.0, 0.0), (60.0, 100.0)],
        )
        region = RegionMap([park, road], _FRAME)

        details = rasterize_region_layer_details(
            region,
            np.array(
                [
                    [20.0, 50.0],  # inside park -> normal grass
                    [50.0, 50.0],  # unlabeled park-road gap -> verge
                    [60.0, 50.0],  # road center -> pavement
                    [100.0, 50.0],  # too far from both -> dirt
                ]
            ),
        )

        self.assertEqual(details.kinds[0], LAYER_KIND_GRASS)
        self.assertEqual(details.transition_pairs[0], "")
        self.assertEqual(details.kinds[1], LAYER_KIND_GRASS)
        self.assertEqual(details.transition_pairs[1], TRANSITION_PARK_ROAD)
        self.assertLess(details.confidence[1], details.confidence[0])
        self.assertEqual(details.kinds[2], LAYER_KIND_PAVEMENT)
        self.assertEqual(details.transition_pairs[2], "")
        self.assertEqual(details.kinds[3], LAYER_KIND_DIRT)
        self.assertEqual(details.transition_pairs[3], "")


class DenseTileDataTest(unittest.TestCase):
    _CUBE_FACE_BASIS = np.array(
        [
            [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]],
            [[0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]],
            [[-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]],
            [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]],
            [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],
        ],
        dtype=np.float64,
    )

    def test_non_gis_cells_get_context_aware_blend_not_pure_dirt(self):
        residential = _square_polygon(
            "landuse",
            1,
            {"landuse": "residential"},
            0.0,
            0.0,
            100.0,
            100.0,
        )
        region = RegionMap([residential], _FRAME)
        weights = _build_layer_weight_tile(
            region,
            [],
            np.array([[50.0, 50.0], [160.0, 50.0]], dtype=np.float64),
        )

        self.assertEqual(weights.shape, (TERRAIN_LAYER_NUM, 2))
        self.assertEqual(int(weights[:, 0].sum()), 255)
        self.assertGreater(weights[LAYER_KIND_GRASS, 0], 120)
        self.assertGreater(weights[LAYER_KIND_GRASS, 1], 120)
        self.assertLess(weights[LAYER_KIND_DIRT, 1], 120)

    def test_dense_weights_keep_hard_water_and_road_masks(self):
        stream = _line(
            "water",
            3,
            {"waterway": "stream"},
            [(0.0, 0.0), (100.0, 0.0)],
        )
        road = _line(
            "road",
            2,
            {"highway": "residential"},
            [(0.0, 50.0), (100.0, 50.0)],
        )
        region = RegionMap([stream, road], _FRAME)
        nearby_meshes = [
            PlacedMesh(
                label="rock_stack_c",
                center=np.array([50.0, 1.0], dtype=np.float64),
                size_scale=1.0,
                yaw=0.0,
            )
        ]
        weights = _build_layer_weight_tile(
            region,
            nearby_meshes,
            np.array([[50.0, 1.0], [50.0, 50.0]], dtype=np.float64),
        )

        self.assertEqual(weights[LAYER_KIND_WATER, 0], 255)
        self.assertEqual(weights[LAYER_KIND_PAVEMENT, 1], 255)
        self.assertEqual(weights[LAYER_KIND_SAND, 1], 0)

    def test_experimental_dual_grid_blends_neighboring_layer_edges(self):
        road = _line(
            "road",
            2,
            {"highway": "residential", "width": "4"},
            [(50.0, 0.0), (50.0, 100.0)],
        )
        cfg = content_config()
        region = RegionMap([road], _FRAME, cfg=cfg)
        cell_en = np.array(
            [
                [50.0, 25.0],
                [62.0, 25.0],
                [50.0, 75.0],
                [62.0, 75.0],
            ],
            dtype=np.float64,
        )

        base = _build_layer_weight_tile(region, [], cell_en)
        cfg.experimental_dual_grid_layer_weights = True
        dual_grid = _build_layer_weight_tile(region, [], cell_en)

        self.assertEqual(dual_grid[LAYER_KIND_PAVEMENT, 0], 255)
        self.assertGreater(
            dual_grid[LAYER_KIND_PAVEMENT, 1],
            base[LAYER_KIND_PAVEMENT, 1],
        )
        self.assertGreater(
            dual_grid[LAYER_KIND_PAVEMENT, 3],
            base[LAYER_KIND_PAVEMENT, 3],
        )

    def test_vegetation_noise_shapes_green_ground_seamlessly_across_leaves(
        self,
    ):
        from engine.location.placement.ground_kernels import vegetated
        from engine.location.placement.noise import face_meters

        resolution = 256
        lawn = np.zeros((TERRAIN_LAYER_NUM, resolution * resolution), np.uint8)
        lawn[LAYER_KIND_DIRT] = 35
        lawn[LAYER_KIND_GRASS] = 220
        lawn[:, :resolution] = 0
        lawn[LAYER_KIND_WATER, :resolution] = 255

        def shaped(leaf_u: int) -> np.ndarray:
            x, y = face_meters(leaf_u, 56056, 17, 8, 6371000.0)
            (out,) = vegetated([(lawn, x, y, 2)])
            self.assertTrue(np.all(out.astype(int).sum(axis=0) == 255))
            return out[LAYER_KIND_GRASS].reshape(resolution, resolution)

        left, right = shaped(52952), shaped(52953)
        self.assertTrue(np.all(left[0] == 0), "water rows keep no grass")
        green = left[1:]
        self.assertLess(green.min(), 160, "clearings thin the grass")
        self.assertEqual(green.max(), 255, "lush pockets fill it")
        # Neighboring leaves meet as neighboring cells within one do.
        seam = np.abs(left[1:, -1].astype(int) - right[1:, 0].astype(int))
        step = np.abs(np.diff(left[1:].astype(int), axis=1))
        self.assertLessEqual(seam.max(), step.max())

    def test_dense_tile_keeps_water_mask_above_soft_sample_resolution(self):
        min_xy, max_xy = tile_local_bounds(
            _FRAME,
            2,
            16,
            52952,
            56056,
            self._CUBE_FACE_BASIS,
        )
        diagonal_stream = _line(
            "water",
            5,
            {"waterway": "stream", "width": "8"},
            [
                (float(min_xy[0]), float(min_xy[1])),
                (float(max_xy[0]), float(max_xy[1])),
            ],
        )

        tile = build_tile_data(
            [diagonal_stream],
            _FRAME,
            content_config(),
            [],
            fid=2,
            lod=16,
            u_idx=52952,
            v_idx=56056,
            lod_num=17,
            resolution_power=8,
            cube_face_basis=self._CUBE_FACE_BASIS,
        )[0]
        water = tile.weights[LAYER_KIND_WATER].reshape(256, 256)

        # The optimized soft terrain pass is sampled coarsely, but hard GIS
        # water cannot use the same 8x8 nearest-neighbor blocks or shoreline
        # edges become visibly jagged.
        blocks = water.reshape(32, 8, 32, 8)
        is_upsampled_8x8 = np.all(blocks == blocks[:, :1, :, :1])
        self.assertFalse(is_upsampled_8x8)

    def test_coarse_tile_filters_meshes_per_leaf_before_weight_build(self):
        import engine.location.placement.leaves as leaves

        min_xy, max_xy = tile_local_bounds(
            _FRAME,
            2,
            13,
            6619,
            7007,
            self._CUBE_FACE_BASIS,
        )
        near_mesh = PlacedMesh(
            label="tree_large_round_a",
            center=(min_xy + max_xy) * 0.5,
            size_scale=1.0,
            yaw=0.0,
        )
        far_mesh = PlacedMesh(
            label="tree_large_round_a",
            center=max_xy + np.array([100_000.0, 100_000.0]),
            size_scale=1.0,
            yaw=0.0,
        )
        mesh_counts: list[int] = []

        def fake_build_tile(region, meshes, cell_en, **_):
            mesh_counts.append(len(meshes))
            return np.zeros(
                (TERRAIN_LAYER_NUM, cell_en.shape[0]), dtype=np.float32
            )

        with mock.patch.object(
            leaves, "_build_layer_weight_tile", fake_build_tile
        ):
            build_tile_data(
                [],
                _FRAME,
                content_config(),
                [near_mesh, far_mesh],
                fid=2,
                lod=13,
                u_idx=6619,
                v_idx=7007,
                lod_num=17,
                resolution_power=8,
                cube_face_basis=self._CUBE_FACE_BASIS,
            )

        self.assertGreater(len(mesh_counts), 1)
        self.assertLess(min(mesh_counts), 2)
        self.assertIn(1, mesh_counts)


class RegionMapTest(unittest.TestCase):
    def test_region_rule_collects_policy_contributions_in_order(self):
        from engine.location.rules import region_rule

        calls: list[str] = []

        class RecordingPolicy(PlacementPolicy):
            def __init__(self, name: str):
                self.name = name

            def apply(
                self, ctx: PlacementPolicyContext
            ) -> PlacementContribution:
                calls.append(self.name)
                return PlacementContribution(
                    meshes=[
                        PlacedMesh(
                            label=self.name,
                            center=np.array(
                                [float(len(ctx.meshes)), 0.0],
                                dtype=np.float64,
                            ),
                            size_scale=1.0,
                            yaw=0.0,
                        )
                    ],
                    spawn_fields=[
                        _runtime_field("vegetation", self.name, self.name)
                    ],
                )

        class OrderedRule(region_rule.RegionRule):
            def policies(self, ctx, region, budget=None):
                return [RecordingPolicy("first"), RecordingPolicy("second")]

        feature = _square_polygon(
            "leisure", 901, {"leisure": "park"}, 0.0, 0.0, 10.0, 10.0
        )
        region = RegionMap([feature], _FRAME)
        semantic = next(
            r for r in region.semantic_regions if r.kind == SemanticKind.PARK
        )
        ctx = PlacementContext(region, content_config())

        meshes, fields = OrderedRule().place(ctx, semantic)

        self.assertEqual(calls, ["first", "second"])
        self.assertEqual([mesh.label for mesh in meshes], ["first", "second"])
        self.assertEqual(
            [field.region_kind for field in fields], ["first", "second"]
        )

    def test_config_region_policy_does_not_accumulate_between_scatters(
        self,
    ):
        class DemoPolicy(PlacementPolicy):
            def apply(
                self, ctx: PlacementPolicyContext
            ) -> PlacementContribution:
                return PlacementContribution(
                    spawn_fields=[
                        _runtime_field(
                            "monster",
                            ctx.semantic.kind,
                            "monster_slime_green",
                        )
                    ]
                )

        cfg = content_config()
        cfg.add_region_policy(DemoPolicy, SemanticKind.PARK)
        feature = _square_polygon(
            "leisure",
            906,
            {"leisure": "park"},
            0.0,
            0.0,
            60.0,
            60.0,
        )

        first = scatter_region([feature], _FRAME, cfg)
        second = scatter_region([feature], _FRAME, cfg)

        for result in (first, second):
            demo_fields = [
                field
                for field in result.spawn_fields
                if field.category == "monster"
            ]
            self.assertEqual(len(demo_fields), 1)
            self.assertEqual(
                demo_fields[0].region_kind, SemanticKind.PARK.value
            )
            self.assertEqual(
                demo_fields[0].config.spawn_types[0].label,
                "monster_slime_green",
            )
        self.assertEqual(
            scatter_region([feature], _FRAME).spawn_fields,
            [],
            "policies stay on the config that carries them",
        )

    def test_config_region_policy_targets_multiple_semantics(self):
        class DemoRegionPolicy(PlacementPolicy):
            def apply(
                self, ctx: PlacementPolicyContext
            ) -> PlacementContribution:
                return PlacementContribution(
                    spawn_fields=[
                        _runtime_field(
                            category="registered_region",
                            region_kind=ctx.semantic.kind,
                            label=f"demo_{ctx.semantic.kind}",
                        )
                    ]
                )

        cfg = content_config()
        cfg.add_region_policy(
            DemoRegionPolicy, SemanticKind.PARK, SemanticKind.RESIDENTIAL
        )
        park = _square_polygon(
            "leisure",
            907,
            {"leisure": "park"},
            0.0,
            0.0,
            60.0,
            60.0,
        )
        residential = _square_polygon(
            "landuse",
            908,
            {"landuse": "residential"},
            80.0,
            0.0,
            140.0,
            60.0,
        )

        result = scatter_region([park, residential], _FRAME, cfg)

        kinds = sorted(
            field.region_kind
            for field in result.spawn_fields
            if field.category == "registered_region"
        )
        self.assertEqual(
            kinds,
            [SemanticKind.PARK.value, SemanticKind.RESIDENTIAL.value],
        )

    def test_config_boundary_policy_extends_boundary_rule(self):
        class DemoBoundaryPolicy(PlacementPolicy):
            def apply(
                self, ctx: PlacementPolicyContext
            ) -> PlacementContribution:
                return PlacementContribution(
                    spawn_fields=[
                        _runtime_field(
                            category="registered_boundary",
                            region_kind=ctx.semantic.kind,
                            label="demo_water_boundary",
                        )
                    ]
                )

        cfg = content_config()
        cfg.add_boundary_policy(DemoBoundaryPolicy, SemanticKind.WATER)
        water = _square_polygon(
            "natural",
            909,
            {"natural": "water"},
            0.0,
            0.0,
            60.0,
            60.0,
        )

        result = scatter_region([water], _FRAME, cfg)

        fields = [
            field
            for field in result.spawn_fields
            if field.category == "registered_boundary"
        ]
        self.assertEqual(len(fields), 1)
        self.assertEqual(fields[0].region_kind, SemanticKind.WATER.value)

    def test_config_policies_are_not_yaml_globals(self):
        with self.assertRaisesRegex(ValueError, "not a YAML global"):
            content_config(
                globals_path=_write("region_policies: {}\n", ".yaml")
            )

    def test_semantic_region_rules_own_distinct_policy_sequences(self):

        park = _square_polygon(
            "leisure", 902, {"leisure": "park"}, 0.0, 0.0, 80.0, 80.0
        )
        residential = _square_polygon(
            "landuse",
            903,
            {"landuse": "residential"},
            100.0,
            0.0,
            180.0,
            80.0,
        )
        region = RegionMap([park, residential], _FRAME)
        ctx = PlacementContext(region, content_config())
        park_region = next(
            r for r in region.semantic_regions if r.kind == SemanticKind.PARK
        )
        residential_region = next(
            r
            for r in region.semantic_regions
            if r.kind == SemanticKind.RESIDENTIAL
        )

        park_rule = _RULES.region[SemanticKind.PARK]
        residential_rule = _RULES.region[SemanticKind.RESIDENTIAL]
        park_policies = park_rule.policies(ctx, park_region)
        residential_policies = residential_rule.policies(
            ctx, residential_region
        )

        self.assertEqual(park_rule.theme_pool, "park")
        self.assertEqual(residential_rule.theme_pool, "residential")
        self.assertEqual(
            [policy.__class__ for policy in park_policies],
            [AnchorClusterPolicy],
        )
        self.assertEqual(
            [policy.__class__ for policy in residential_policies],
            [AnchorClusterPolicy],
        )
        self.assertNotEqual(
            [theme.theme_id for theme in park_policies[0].themes],
            [theme.theme_id for theme in residential_policies[0].themes],
        )

    def test_builtin_rules_are_the_rule_modules_tables(self):
        boundary_module = importlib.import_module(
            "engine.location.rules.boundry_rule"
        )
        region_module = importlib.import_module(
            "engine.location.rules.region_rule"
        )
        transition_module = importlib.import_module(
            "engine.location.rules.transition_rule"
        )

        self.assertEqual(
            set(_RULES.region), set(region_module.build_region_rules())
        )
        self.assertIsInstance(
            _RULES.region[SemanticKind.BUILDING],
            region_module.BuildingRegionRule,
        )
        self.assertIsInstance(
            _RULES.transition[frozenset((SemanticKind.PARK, "road"))],
            transition_module.ParkRoadTransitionRule,
        )
        self.assertIsInstance(
            _RULES.region[SemanticKind.PARK], region_module.ThemeRegionRule
        )
        self.assertIsInstance(
            _RULES.boundary[SemanticKind.RESIDENTIAL],
            boundary_module.ResidentialBoundaryRule,
        )

    def test_rules_reach_is_their_farthest_band(self):
        cfg = content_config()
        self.assertEqual(
            _RULES.reach_m(cfg), max(cfg.transition_radius, 9.0, 7.0, 1.5)
        )

    def test_features_are_normalized_into_semantic_regions(self):
        park = _square_polygon(
            "leisure", 1, {"leisure": "park"}, 0.0, 0.0, 20.0, 20.0
        )
        residential = _square_polygon(
            "landuse",
            2,
            {"landuse": "residential"},
            30.0,
            0.0,
            50.0,
            20.0,
        )
        building = _square_polygon(
            "building", 3, {"building": "yes"}, 60.0, 0.0, 70.0, 10.0
        )
        water = _square_polygon(
            "water", 4, {"natural": "water"}, 80.0, 0.0, 90.0, 10.0
        )
        road = _line(
            "road", 5, {"highway": "residential"}, [(0.0, 30.0), (90.0, 30.0)]
        )

        region = RegionMap([park, residential, building, water, road], _FRAME)

        kinds = {semantic.kind for semantic in region.semantic_regions}
        self.assertIn("park", kinds)
        self.assertIn("residential", kinds)
        self.assertIn("building", kinds)
        self.assertIn("water", kinds)
        self.assertIn("road", kinds)

    def test_an_app_maps_its_own_osm_tags_through_the_config(self):
        quarry = _square_polygon(
            "landuse", 1, {"landuse": "quarry"}, 0.0, 0.0, 20.0, 20.0
        )
        beach = _square_polygon(
            "area", 2, {"surface": "sand"}, 30.0, 0.0, 50.0, 20.0
        )
        self.assertEqual(
            [
                r.kind
                for r in RegionMap([quarry, beach], _FRAME).semantic_regions
            ],
            ["generic_landuse"],
        )
        cfg = content_config()
        cfg.osm_kinds = cfg.osm_kinds.with_area(
            "landuse", "quarry", "scrub"
        ).with_area("surface", "sand", "meadow")
        region = RegionMap([quarry, beach], _FRAME, cfg=cfg)
        self.assertEqual(
            [r.kind for r in region.semantic_regions], ["scrub", "meadow"]
        )

    def test_footprint_categories_are_config(self):
        cfg = content_config()
        mesh = PlacedMesh(
            label="building", center=np.zeros(2), size_scale=1.0, yaw=0.0
        )
        self.assertEqual(mesh_footprint(mesh, cfg=cfg).radius, 6.0)
        cfg.footprint_specs["building"] = MeshFootprintSpec(9.0)
        self.assertEqual(mesh_footprint(mesh, cfg=cfg).radius, 9.0)

    def test_city_tags_preserve_richer_semantic_kinds(self):
        features = [
            _square_polygon(
                "landuse", 11, {"landuse": "cemetery"}, 0.0, 0.0, 10.0, 10.0
            ),
            _square_polygon(
                "landuse", 12, {"landuse": "farmland"}, 20.0, 0.0, 30.0, 10.0
            ),
            _square_polygon(
                "leisure", 13, {"leisure": "garden"}, 40.0, 0.0, 50.0, 10.0
            ),
            _square_polygon(
                "natural", 14, {"natural": "wetland"}, 60.0, 0.0, 70.0, 10.0
            ),
            _square_polygon(
                "landuse", 15, {"landuse": "commercial"}, 80.0, 0.0, 90.0, 10.0
            ),
        ]

        region = RegionMap(features, _FRAME)
        kinds = {semantic.kind for semantic in region.semantic_regions}

        self.assertIn(SemanticKind.CEMETERY, kinds)
        self.assertIn(SemanticKind.FARMLAND, kinds)
        self.assertIn(SemanticKind.GARDEN, kinds)
        self.assertIn(SemanticKind.WETLAND, kinds)
        self.assertIn(SemanticKind.COMMERCIAL, kinds)

    def test_layer_tag_dict_drives_water_and_road_classification(self):
        pond = _square_polygon(
            "natural", 11, {"natural": "water"}, 0.0, 0.0, 20.0, 20.0
        )
        road = _line(
            "highway",
            12,
            {"highway": "residential"},
            [(40.0, 0.0), (40.0, 40.0)],
        )
        region = RegionMap([pond, road], _FRAME)

        kinds = {semantic.kind for semantic in region.semantic_regions}
        self.assertIn("water", kinds)
        self.assertIn("road", kinds)

        cells = np.array([[10.0, 10.0], [40.0, 20.0]])
        layers = rasterize_region_layers(region, cells)
        self.assertEqual(layers[0], LAYER_KIND_WATER)
        self.assertEqual(layers[1], LAYER_KIND_PAVEMENT)

    def test_overlapping_building_footprints_emit_one_building_mesh(self):
        building_a = _square_polygon(
            "building", 701, {"building": "yes"}, 0.0, 0.0, 12.0, 12.0
        )
        building_b = _square_polygon(
            "building", 702, {"building": "yes"}, 3.0, 3.0, 15.0, 15.0
        )

        result = scatter_region([building_a, building_b], _FRAME)
        building_meshes = [
            mesh for mesh in result.meshes if mesh.label == "building"
        ]

        self.assertEqual(len(building_meshes), 1)

    def test_region_meshes_keep_clear_of_building_footprints(self):
        residential = _square_polygon(
            "landuse",
            711,
            {"landuse": "residential"},
            0.0,
            0.0,
            140.0,
            140.0,
        )
        building = _square_polygon(
            "building",
            712,
            {"building": "yes"},
            45.0,
            45.0,
            75.0,
            75.0,
        )

        result = scatter_region([residential, building], _FRAME)
        decorative = [
            mesh for mesh in result.meshes if mesh.label != "building"
        ]
        building_mesh = next(
            mesh for mesh in result.meshes if mesh.label == "building"
        )
        building_footprint = mesh_footprint(building_mesh, cfg=_CFG)

        for mesh in decorative:
            self.assertFalse(
                footprints_overlap(
                    building_footprint, mesh_footprint(mesh, cfg=_CFG)
                )
            )

    def test_dispatch_registries_use_rule_objects(self):
        transition = _RULES.transition[frozenset(("park", "road"))]

        self.assertEqual(transition.transition_pair, TRANSITION_PARK_ROAD)
        self.assertTrue(hasattr(transition, "classify_layer"))
        self.assertTrue(_RULES.region["road"].blocks_meshes())
        self.assertFalse(_RULES.region["park"].blocks_meshes())

    def test_road_buffer_blocks_nearby_points(self):
        road = _line(
            "road", 2, {"highway": "primary"}, [(0.0, 0.0), (100.0, 0.0)]
        )
        region = RegionMap([road], _FRAME)

        # Primary default width 14 m -> half 7 m, plus its 2 m sidewalk and
        # the 1.5 m safety buffer.
        pts = np.array([[50.0, 10.0], [50.0, 11.0]])
        blocked = region.exclude_all(pts)

        self.assertTrue(blocked[0])
        self.assertFalse(blocked[1])

    def test_exclude_regions_blocks_only_selected_semantic_regions(self):
        park = _square_polygon(
            "leisure", 20, {"leisure": "park"}, 0.0, 0.0, 40.0, 40.0
        )
        building = _square_polygon(
            "building", 21, {"building": "yes"}, 80.0, 0.0, 120.0, 40.0
        )
        region = RegionMap([park, building], _FRAME)
        building_region = next(
            semantic
            for semantic in region.semantic_regions
            if semantic.kind == SemanticKind.BUILDING
        )
        pts = np.array([[20.0, 20.0], [100.0, 20.0]], dtype=np.float64)

        blocked = region.exclude_regions(pts, [building_region])

        self.assertFalse(blocked[0])
        self.assertTrue(blocked[1])

    def test_exclude_all_blocks_polygons_and_buffered_lines(self):
        park = _square_polygon(
            "leisure", 30, {"leisure": "park"}, 0.0, 0.0, 40.0, 40.0
        )
        road = _line(
            "road",
            31,
            {"highway": "primary"},
            [(80.0, 0.0), (160.0, 0.0)],
        )
        stream = _line(
            "water",
            32,
            {"waterway": "stream"},
            [(80.0, 40.0), (160.0, 40.0)],
        )
        region = RegionMap([park, road, stream], _FRAME)
        pts = np.array(
            [
                [20.0, 20.0],
                [100.0, 3.0],
                [100.0, 41.0],
                [100.0, 80.0],
            ],
            dtype=np.float64,
        )

        blocked = region.exclude_all(pts)

        self.assertTrue(blocked[0])
        self.assertTrue(blocked[1])
        self.assertTrue(blocked[2])
        self.assertFalse(blocked[3])

    def test_semantic_regions_own_cached_query_geometry(self):
        park = _square_polygon(
            "leisure", 330, {"leisure": "park"}, 0.0, 0.0, 40.0, 40.0
        )
        road = _line(
            "road",
            331,
            {"highway": "primary"},
            [(80.0, 0.0), (160.0, 0.0)],
        )
        region = RegionMap([park, road], _FRAME)

        self.assertFalse(hasattr(region, "_selection_cache"))
        self.assertFalse(hasattr(region, "_keyed_selection_cache"))

        park_region = next(
            item
            for item in region.semantic_regions
            if item.kind == SemanticKind.PARK
        )
        road_region = next(
            item
            for item in region.semantic_regions
            if item.kind == SemanticKind.ROAD
        )

        self.assertIsNotNone(park_region.bounds_min)
        self.assertIsNotNone(park_region.bounds_max)
        self.assertGreater(park_region.ring_segment_starts.shape[0], 0)
        self.assertEqual(
            park_region.ring_segment_starts.shape,
            park_region.ring_segment_ends.shape,
        )
        self.assertIsNotNone(road_region.bounds_min)
        self.assertIsNotNone(road_region.bounds_max)
        self.assertGreater(road_region.line_segment_starts.shape[0], 0)
        self.assertEqual(
            road_region.line_segment_starts.shape,
            road_region.line_segment_ends.shape,
        )
        self.assertEqual(
            road_region.line_segment_starts.shape[0],
            road_region.line_segment_buffers.shape[0],
        )

    def test_region_spatial_index_matches_exact_exclusion_checks(self):
        from engine.location.placement.geometry import (
            _points_in_polygon,
            _segment_distances,
        )

        park = _square_polygon(
            "leisure", 430, {"leisure": "park"}, 0.0, 0.0, 40.0, 40.0
        )
        building = _square_polygon(
            "building", 431, {"building": "yes"}, 90.0, 0.0, 130.0, 40.0
        )
        road = _line(
            "road",
            432,
            {"highway": "primary"},
            [(0.0, 80.0), (180.0, 80.0)],
        )
        region = RegionMap([park, building, road], _FRAME)
        points = np.array(
            [
                [20.0, 20.0],
                [110.0, 20.0],
                [150.0, 83.0],
                [150.0, 100.0],
                [1000.0, 1000.0],
            ],
            dtype=np.float64,
        )
        selected = list(region.semantic_regions)

        exact = np.zeros(points.shape[0], dtype=bool)
        for semantic in selected:
            if semantic.ring is not None:
                exact |= _points_in_polygon(points, semantic.ring)
                continue
            if semantic.line is None:
                continue
            starts = semantic.line[:-1]
            ends = semantic.line[1:]
            buffers = np.full(starts.shape[0], float(semantic.buffer))
            distances = _segment_distances(points, starts, ends)
            exact |= distances <= float(buffers.max())

        self.assertTrue(
            np.array_equal(region.exclude_regions(points, selected), exact)
        )

    def test_mesh_footprint_spatial_index_uses_aabb_not_radius_only(self):
        ctx = PlacementContext(RegionMap([], _FRAME), content_config())
        self.assertFalse(hasattr(ctx, "footprints"))
        self.assertFalse(hasattr(ctx, "region_exclusion_cache"))
        placed_mesh = PlacedMesh(
            label="placed_long_box",
            center=np.array([0.0, 0.0], dtype=np.float64),
            size_scale=1.0,
            yaw=0.0,
        )
        placed_footprint = MeshFootprint(
            label=placed_mesh.label,
            center=placed_mesh.center,
            radius=0.1,
            yaw=0.0,
            box_size=np.array([100.0, 2.0], dtype=np.float64),
        )
        register_mesh(ctx, placed_mesh, placed_footprint)

        candidate = PlacedMesh(
            label="candidate_box",
            center=np.array([40.0, 0.0], dtype=np.float64),
            size_scale=1.0,
            yaw=0.0,
        )
        candidate_footprint = MeshFootprint(
            label=candidate.label,
            center=candidate.center,
            radius=0.1,
            yaw=0.0,
            box_size=np.array([1.0, 1.0], dtype=np.float64),
        )

        self.assertFalse(can_place_mesh(ctx, candidate, candidate_footprint))

    def test_a_stage_keeps_clear_of_the_occupancy_it_is_given(self):
        region = RegionMap([], _FRAME)
        ctx = PlacementContext(region, content_config())
        placed_mesh = PlacedMesh(
            label="placed_tree",
            center=np.array([4.0, 5.0], dtype=np.float64),
            size_scale=1.0,
            yaw=0.0,
        )
        placed_footprint = MeshFootprint(
            label=placed_mesh.label,
            center=placed_mesh.center,
            radius=2.0,
            yaw=0.0,
            box_size=None,
        )
        register_mesh(ctx, placed_mesh, placed_footprint)

        replay_ctx = PlacementContext(
            region, content_config(), claims=ctx.claims.close().open()
        )
        fresh_ctx = PlacementContext(region, content_config())
        candidate = PlacedMesh(
            label="candidate_tree",
            center=np.array([5.0, 5.0], dtype=np.float64),
            size_scale=1.0,
            yaw=0.0,
        )
        candidate_footprint = MeshFootprint(
            label=candidate.label,
            center=candidate.center,
            radius=2.0,
            yaw=0.0,
            box_size=None,
        )

        self.assertFalse(
            can_place_mesh(replay_ctx, candidate, candidate_footprint)
        )
        self.assertTrue(
            can_place_mesh(fresh_ctx, candidate, candidate_footprint)
        )
        self.assertEqual(fresh_ctx.claims.count, 0)

    def test_an_occupancy_handed_on_is_spent(self):
        occupancy = Occupancy.empty()
        claims = occupancy.open()
        footprint = MeshFootprint(
            label="tree",
            center=np.array([0.0, 0.0]),
            radius=1.0,
            yaw=0.0,
        )
        claims.reserve(footprint)
        with self.assertRaisesRegex(RuntimeError, "handed on"):
            occupancy.overlaps(footprint)
        branch = claims.close()
        copy = branch.copy()
        copy.open().reserve(footprint)
        self.assertEqual(branch.count, 1)
        with self.assertRaisesRegex(RuntimeError, "handed on"):
            claims.reserve(footprint)

    def test_claims_stop_placing_at_their_budget(self):
        claims = Occupancy.empty().open(budget=2)
        footprints = [
            MeshFootprint(
                label=str(i),
                center=np.array([10.0 * i, 0.0]),
                radius=1.0,
                yaw=0.0,
            )
            for i in range(3)
        ]
        claims.reserve(footprints[0])
        self.assertTrue(claims.place(footprints[1]))
        self.assertTrue(claims.place(footprints[2]))
        self.assertTrue(claims.full)
        self.assertFalse(claims.place(footprints[0]))
        self.assertEqual(claims.count, 3)

    def test_budgets_leave_no_claims_for_meshes_they_drop(self):
        cfg = content_config()
        cfg.max_region_meshes = 3
        cfg.max_fill_meshes = 0
        feature = _square_polygon(
            "leisure", 910, {"leisure": "park"}, 0.0, 0.0, 120.0, 120.0
        )
        result = scatter_region([feature], _FRAME, cfg)
        placed = [mesh for mesh in result.meshes if mesh.archetype != "road"]
        self.assertEqual(len(placed), 3)
        self.assertEqual(
            sorted(f.label for f in result.occupancy.footprints),
            sorted(mesh.label for mesh in placed),
        )

    def test_occupancy_saves_footprint_records_for_replay(self):
        region = RegionMap([], _FRAME)
        ctx = PlacementContext(region, content_config())
        circle_mesh = PlacedMesh(
            label="circle_tree",
            center=np.array([10.0, 12.0], dtype=np.float64),
            size_scale=1.0,
            yaw=0.25,
        )
        box_mesh = PlacedMesh(
            label="box_fence",
            center=np.array([30.0, 40.0], dtype=np.float64),
            size_scale=1.0,
            yaw=0.5,
        )
        register_mesh(
            ctx,
            circle_mesh,
            MeshFootprint(
                label=circle_mesh.label,
                center=circle_mesh.center,
                radius=2.0,
                yaw=circle_mesh.yaw,
                box_size=None,
            ),
        )
        register_mesh(
            ctx,
            box_mesh,
            MeshFootprint(
                label=box_mesh.label,
                center=box_mesh.center,
                radius=0.5,
                yaw=box_mesh.yaw,
                box_size=np.array([6.0, 2.0], dtype=np.float64),
            ),
        )

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "footprints.npz"
            ctx.claims.close().save(path)
            reloaded = Occupancy.load(path)

        self.assertEqual(reloaded.count, 2)
        self.assertIsNotNone(reloaded.footprints[1].box_size)
        self.assertIsNone(reloaded.footprints[0].box_size)
        candidate = MeshFootprint(
            label="candidate",
            center=np.array([10.5, 12.0], dtype=np.float64),
            radius=1.0,
            yaw=0.0,
            box_size=None,
        )
        nearby = reloaded.overlapping(candidate)

        self.assertEqual(
            [footprint.label for footprint in nearby], ["circle_tree"]
        )

    def test_footprint_index_matches_pairwise_overlap(self):
        rng = np.random.default_rng(3)
        bounds = (np.array([0.0, 0.0]), np.array([100.0, 100.0]))

        def random_footprint(i: int) -> MeshFootprint:
            box = rng.random() < 0.5
            return MeshFootprint(
                label=str(i),
                center=rng.uniform(-10.0, 110.0, 2),
                radius=float(rng.uniform(0.3, 6.0)),
                yaw=float(rng.uniform(-np.pi, np.pi)),
                box_size=rng.uniform(0.5, 12.0, 2) if box else None,
            )

        for clip in (bounds, None):
            placed = [random_footprint(i) for i in range(300)]
            index = Occupancy.empty(clip, grid_size=8).claimed(placed)
            index.validate()
            for i in range(300):
                candidate = random_footprint(1000 + i)
                expected = [
                    f for f in placed if footprints_overlap(candidate, f)
                ]
                self.assertEqual(index.overlapping(candidate), expected)
                self.assertEqual(index.overlaps(candidate), bool(expected))

    def test_water_line_blocks_nearby_points(self):
        stream = _line(
            "water",
            3,
            {"waterway": "stream"},
            [(0.0, 0.0), (100.0, 0.0)],
        )
        region = RegionMap([stream], _FRAME)

        pts = np.array([[50.0, 1.0], [50.0, 10.0]])
        blocked = region.exclude_all(pts)

        self.assertTrue(blocked[0])
        self.assertFalse(blocked[1])


def _write(text: str, suffix: str) -> str:
    handle = tempfile.NamedTemporaryFile(
        "w", suffix=suffix, delete=False, encoding="utf-8"
    )
    handle.write(text)
    handle.close()
    return handle.name


class ConfigLoaderTest(unittest.TestCase):
    def test_default_layer_maps_are_loaded_from_yaml(self):
        cfg = content_config()

        self.assertEqual(cfg.region_layer_label["plantable"], "grass")
        self.assertEqual(cfg.region_layer_kind["water"], LAYER_KIND_WATER)

    def test_yaml_overrides_globals_and_maps(self):
        text = (
            "road_safety_margin: 3.0\n"
            "building_min_footprint_m2: 30.0\n"
            "region_layer_label:\n  plantable: meadow\n"
        )
        cfg = PlacementConfig.from_yaml(_write(text, ".yaml"))
        self.assertEqual(cfg.road_safety_margin, 3.0)
        self.assertEqual(cfg.building_min_footprint_m2, 30.0)
        self.assertEqual(cfg.region_layer_label["plantable"], "meadow")

    def test_yaml_enables_experimental_dual_grid_layer_weights(self):
        text = (
            "experimental_dual_grid_layer_weights: true\n"
            "dual_grid_layer_blend_strength: 0.35\n"
        )
        cfg = PlacementConfig.from_yaml(_write(text, ".yaml"))

        self.assertTrue(cfg.experimental_dual_grid_layer_weights)
        self.assertEqual(cfg.dual_grid_layer_blend_strength, 0.35)

    def test_unknown_global_key_is_rejected(self):
        path = _write("road_safety_margin: 2.0\nnope: 1\n", ".yaml")
        with self.assertRaises(ValueError):
            PlacementConfig.from_yaml(path)

    def test_default_theme_files_load(self):
        cfg = content_config()

        self.assertIn("tree_large_round_a", cfg.theme_library.assets)
        self.assertIn("park_tree_cluster", cfg.theme_library.anchor_themes)
        self.assertEqual(
            cfg.theme_library.region_theme_pools["park"][0],
            "park_tree_cluster",
        )
        self.assertEqual(
            cfg.theme_library.boundary_themes["residential_edge"].field_labels,
            (
                "tree_large_round_a",
                "tree_large_pine_b",
                "grass_patch_b",
                "flower_yellow_single",
            ),
        )

    def test_custom_theme_config_drives_region_policy(self):
        asset_path = _write(
            (
                "assets:\n"
                "  custom_tree:\n"
                "    scale_range: [1.0, 1.0]\n"
                "    footprint: tree\n"
                "  custom_flower:\n"
                "    scale_range: [0.5, 0.5]\n"
                "    footprint: none\n"
            ),
            ".yaml",
        )
        theme_path = _write(
            (
                "scenic_labels: []\n"
                "themes:\n"
                "  custom_glade:\n"
                "    output: static\n"
                "    focal_labels: [custom_tree]\n"
                "    support_labels: [custom_flower]\n"
                "    signature_labels: [custom_tree]\n"
                "    field_labels: [custom_flower]\n"
                "    anchor_radius_range: [8.0, 16.0]\n"
                "    support_radius_range: [4.0, 6.0]\n"
                "region_theme_pools:\n"
                "  park: [custom_glade]\n"
            ),
            ".yaml",
        )
        cfg = content_config(asset_path=asset_path, theme_path=theme_path)
        park = _square_polygon(
            "leisure", 77, {"leisure": "park"}, 0.0, 0.0, 100.0, 100.0
        )

        result = scatter_region([park], _FRAME, cfg)
        labels = _labels(result)

        self.assertEqual(result.spawn_fields, [])
        self.assertIn("custom_tree", labels)
        self.assertIn("custom_flower", labels)

    def test_custom_boundary_theme_drives_residential_edge(self):
        asset_path = _write(
            (
                "assets:\n"
                "  custom_fence:\n"
                "    scale_range: [0.9, 0.9]\n"
                "    footprint: fence\n"
                "  custom_tree:\n"
                "    scale_range: [1.2, 1.2]\n"
                "    footprint: tree\n"
                "  custom_grass:\n"
                "    scale_range: [0.4, 0.4]\n"
                "    footprint: none\n"
            ),
            ".yaml",
        )
        theme_path = _write(
            (
                "boundary_themes:\n"
                "  residential_edge:\n"
                "    mesh_labels: [custom_fence]\n"
                "    field_labels: [custom_tree, custom_grass]\n"
                "    baked_field_labels: [custom_tree]\n"
                "    radius: 5.5\n"
                "    density: 0.10\n"
                "    min_spacing: 0.65\n"
            ),
            ".yaml",
        )
        cfg = content_config(asset_path=asset_path, theme_path=theme_path)
        residential = _square_polygon(
            "landuse",
            78,
            {"landuse": "residential"},
            0.0,
            0.0,
            100.0,
            100.0,
        )

        result = scatter_region([residential], _FRAME, cfg)
        mesh_labels = {mesh.label for mesh in result.meshes}

        self.assertEqual(result.spawn_fields, [])
        self.assertIn("custom_fence", mesh_labels)
        self.assertIn("custom_tree", mesh_labels)
        self.assertIn("custom_grass", mesh_labels)

    def test_custom_open_gap_theme_drives_generic_gap_assets(self):
        asset_path = _write(
            (
                "assets:\n"
                "  custom_gap_mesh:\n"
                "    scale_range: [1.4, 1.4]\n"
                "    footprint: prop\n"
                "  custom_gap_grass:\n"
                "    scale_range: [0.3, 0.3]\n"
                "    footprint: none\n"
            ),
            ".yaml",
        )
        theme_path = _write(
            (
                "open_gap_themes:\n"
                "  water_residential_gap:\n"
                "    kind_a: water\n"
                "    kind_b: residential\n"
                "    mesh_labels: [custom_gap_mesh]\n"
                "    field_labels: [custom_gap_grass]\n"
                "    mesh_salt: 241\n"
                "    field_salt: 225\n"
            ),
            ".yaml",
        )
        cfg = content_config(asset_path=asset_path, theme_path=theme_path)
        water = _square_polygon(
            "natural",
            79,
            {"natural": "water"},
            0.0,
            0.0,
            40.0,
            160.0,
        )
        residential = _square_polygon(
            "landuse",
            80,
            {"landuse": "residential"},
            100.0,
            0.0,
            180.0,
            160.0,
        )

        result = scatter_region([water, residential], _FRAME, cfg)
        custom_gap_meshes = [
            mesh for mesh in result.meshes if mesh.label == "custom_gap_mesh"
        ]
        custom_gap_grass = [
            mesh for mesh in result.meshes if mesh.label == "custom_gap_grass"
        ]

        self.assertEqual(result.spawn_fields, [])
        self.assertGreater(len(custom_gap_meshes), 0)
        self.assertTrue(
            all(mesh.size_scale == 1.4 for mesh in custom_gap_meshes)
        )
        self.assertGreater(len(custom_gap_grass), 0)
        self.assertTrue(
            all(mesh.size_scale == 0.3 for mesh in custom_gap_grass)
        )

    def test_unknown_theme_asset_id_is_rejected(self):
        asset_path = _write(
            (
                "assets:\n"
                "  custom_tree:\n"
                "    scale_range: [1.0, 1.0]\n"
                "    footprint: tree\n"
            ),
            ".yaml",
        )
        theme_path = _write(
            (
                "themes:\n"
                "  bad_theme:\n"
                "    focal_labels: [custom_tree]\n"
                "    support_labels: [missing_flower]\n"
                "    signature_labels: [custom_tree]\n"
                "region_theme_pools:\n"
                "  park: [bad_theme]\n"
            ),
            ".yaml",
        )

        with self.assertRaises(ValueError):
            content_config(asset_path=asset_path, theme_path=theme_path)


if __name__ == "__main__":
    unittest.main()

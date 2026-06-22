import importlib
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement import (
    BOUNDARY_RULES,
    LAYER_KIND_DIRT,
    LAYER_KIND_GRASS,
    LAYER_KIND_PAVEMENT,
    LAYER_KIND_SAND,
    LAYER_KIND_WATER,
    REGION_RULES,
    TERRAIN_LAYER_NUM,
    TRANSITION_PARK_ROAD,
    TRANSITION_RULES,
    AnchorClusterPolicy,
    PlacedMesh,
    PlacementConfig,
    PlacementContext,
    PlacementContribution,
    PlacementPolicy,
    PlacementPolicyContext,
    RegionMap,
    SemanticKind,
    SpawnField,
    SpawnFieldShape,
    SpawnTypeWeight,
    _build_layer_weight_tile,
    build_tile_data,
    footprints_overlap,
    mesh_footprint,
    rasterize_region_layer_details,
    rasterize_region_layers,
    scatter_region,
    tile_local_bounds,
)

_CONFIG_DIR = Path(__file__).resolve().parent.parent / "configs"

_ANCHOR = GlobalPosition(30.0, 120.0, 0.0)
_M_PER_DEG = math.pi * 6_378_137.0 / 180.0
_COS_LAT = math.cos(math.radians(_ANCHOR.latitude))


def _local_to_lonlat(east_m: float, north_m: float) -> tuple[float, float]:
    lat = _ANCHOR.latitude + north_m / _M_PER_DEG
    lon = _ANCHOR.longitude + east_m / (_M_PER_DEG * _COS_LAT)
    return (lat, lon)


def _square_polygon(kind, osm_id, tags, e0, n0, e1, n1, geom="polygon"):
    corners = [(e0, n0), (e0, n1), (e1, n1), (e1, n0), (e0, n0)]
    coords = [_local_to_lonlat(e, n) for e, n in corners]
    return GISFeature(kind, "way", osm_id, tags, geom, coords)


def _line(kind, osm_id, tags, pts):
    coords = [_local_to_lonlat(e, n) for e, n in pts]
    return GISFeature(kind, "way", osm_id, tags, "line", coords)


def _centers(result) -> np.ndarray:
    if not result.meshes:
        return np.zeros((0, 2))
    return np.array([[m.center[0], m.center[1]] for m in result.meshes])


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
    footprints = [mesh_footprint(mesh) for mesh in meshes]
    for i, first in enumerate(footprints):
        for second in footprints[i + 1 :]:
            testcase.assertFalse(
                footprints_overlap(first, second),
                f"{first.label} overlaps {second.label}",
            )


class ScatterRegionTest(unittest.TestCase):
    def test_meshes_land_inside_the_plantable_polygon(self):
        forest = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 100.0, 100.0
        )

        result = scatter_region([forest], _ANCHOR)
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

        result = scatter_region([forest, road], _ANCHOR)
        centers = _centers(result)

        self.assertGreater(centers.shape[0], 0)
        # half width 3 m + default safety margin 1.5 m = 4.5 m clearance.
        dist_to_road = np.abs(centers[:, 1] - 50.0)
        self.assertTrue(np.all(dist_to_road > 4.0))

    def test_no_mesh_is_placed_inside_a_building(self):
        forest = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 100.0, 100.0
        )
        building = _square_polygon(
            "building", 2, {"building": "yes"}, 20.0, 20.0, 40.0, 40.0
        )

        result = scatter_region([forest, building], _ANCHOR)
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

    def test_placement_is_deterministic(self):
        forest = _square_polygon(
            "landuse", 99, {"landuse": "forest"}, 0.0, 0.0, 80.0, 80.0
        )

        a = _centers(scatter_region([forest], _ANCHOR))
        b = _centers(scatter_region([forest], _ANCHOR))

        np.testing.assert_array_equal(a, b)

    def test_plantable_region_emits_vegetation_spawn_field(self):
        meadow = _square_polygon(
            "landuse", 101, {"landuse": "meadow"}, 0.0, 0.0, 100.0, 60.0
        )
        cfg = PlacementConfig(
            vegetation=[
                type(PlacementConfig().vegetation[0])(
                    label="grass_blade_a",
                    category="grass",
                    rarity={"grass": 0.7},
                    num_limit=1000,
                    size_range=(0.4, 0.9),
                    spacing=0.35,
                ),
                type(PlacementConfig().vegetation[0])(
                    label="flower_yellow_single",
                    category="flower",
                    rarity={"grass": 0.3},
                    num_limit=1000,
                    size_range=(0.2, 0.5),
                    spacing=0.6,
                ),
            ],
        )

        result = scatter_region([meadow], _ANCHOR, cfg)

        self.assertGreaterEqual(len(result.spawn_fields), 1)
        field = result.spawn_fields[0]
        self.assertEqual(field.category, "vegetation")
        self.assertEqual(field.region_kind, "grass")
        self.assertTrue(field.field_id.startswith("vegetation:101:grass:"))
        self.assertFalse(hasattr(field, "blocked_semantics"))
        self.assertFalse(hasattr(field, "collision_policy"))
        self.assertGreater(field.shape.radius, 0.0)
        self.assertGreater(field.density, 0.0)
        self.assertEqual(field.shape.points.shape, (1, 2))
        self.assertTrue(0.0 <= field.shape.points[0, 0] <= 100.0)
        self.assertTrue(0.0 <= field.shape.points[0, 1] <= 60.0)
        self.assertEqual(
            [(entry.label, entry.weight) for entry in field.spawn_types],
            [("grass_blade_a", 0.7), ("flower_yellow_single", 0.3)],
        )
        self.assertEqual(field.spawn_types[0].scale_range, (0.4, 0.9))

    def test_water_boundary_emits_bank_spawn_fields(self):
        water = _square_polygon(
            "natural",
            102,
            {"natural": "water"},
            0.0,
            0.0,
            80.0,
            40.0,
        )

        result = scatter_region([water], _ANCHOR)

        bank_fields = [
            field
            for field in result.spawn_fields
            if field.region_kind == "water_bank"
        ]
        self.assertGreater(len(bank_fields), 0)
        self.assertTrue(
            all(
                field.field_id.startswith("vegetation:102:water_bank:")
                for field in bank_fields
            )
        )
        self.assertTrue(
            all(field.category == "vegetation" for field in bank_fields)
        )

    def test_residential_edge_spawns_real_tree_meshes_and_runtime_groundcover(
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

        result = scatter_region([residential], _ANCHOR)
        region = RegionMap([residential], _ANCHOR)
        semantic = next(
            item
            for item in region.semantic_regions
            if item.kind == SemanticKind.RESIDENTIAL
        )
        meshes, _ = BOUNDARY_RULES[SemanticKind.RESIDENTIAL].place(
            PlacementContext(region, PlacementConfig(), {}),
            semantic,
        )
        edge_field = next(
            field
            for field in result.spawn_fields
            if field.region_kind == "residential_edge"
        )
        labels = {entry.label for entry in edge_field.spawn_types}

        self.assertIn("hedge_segment", labels)
        self.assertIn("tree_large_round_a", labels)
        self.assertIn("tree_large_pine_b", labels)
        self.assertIn("grass_patch_b", labels)
        self.assertIn("flower_yellow_single", labels)
        self.assertFalse(
            any(
                hasattr(entry, "collision_policy")
                for entry in edge_field.spawn_types
            )
        )
        self.assertTrue(
            {
                "tree_large_round_a",
                "tree_large_pine_b",
            }
            & {mesh.label for mesh in meshes}
        )

    def test_mesh_budget_reaches_later_plantable_regions(self):
        big_first = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 200.0, 200.0
        )
        small_later = _square_polygon(
            "landuse", 2, {"landuse": "forest"}, 300.0, 0.0, 340.0, 40.0
        )
        cfg = PlacementConfig(max_meshes=20)

        result = scatter_region([big_first, small_later], _ANCHOR, cfg)
        centers = _scatter_centers(result)

        in_small = (
            (centers[:, 0] >= 300.0)
            & (centers[:, 0] <= 340.0)
            & (centers[:, 1] >= 0.0)
            & (centers[:, 1] <= 40.0)
        )
        self.assertTrue(np.any(in_small))

    def test_park_scatter_clusters_around_a_focal_anchor(self):
        park = _square_polygon(
            "leisure", 7, {"leisure": "park"}, 0.0, 0.0, 100.0, 100.0
        )
        cfg = PlacementConfig(
            max_meshes=31,
            vegetation=[
                type(PlacementConfig().vegetation[0])(
                    label="plant",
                    category="plant",
                    rarity={"park": 1.0},
                    num_limit=1000,
                    size_range=(0.5, 1.0),
                    spacing=4.0,
                )
            ],
        )

        result = scatter_region([park], _ANCHOR, cfg)
        centers = _scatter_centers(result)
        centroid = np.array([50.0, 50.0])
        distance_to_focal = np.linalg.norm(centers - centroid, axis=1)

        self.assertGreaterEqual(centers.shape[0], 9)
        self.assertLessEqual(distance_to_focal.max(), 32.0)

    def test_building_region_emits_building_mesh_without_vegetation(self):
        building = _square_polygon(
            "building", 2, {"building": "yes"}, 0.0, 0.0, 50.0, 50.0
        )

        result = scatter_region([building], _ANCHOR)

        # Buildings own their own mesh placement and still block vegetation.
        self.assertEqual(_scatter_centers(result).shape[0], 0)
        building_meshes = [m for m in result.meshes if m.label == "building"]
        self.assertEqual(len(building_meshes), 1)

    def test_residential_region_emits_sparse_clusters(self):
        residential = _square_polygon(
            "landuse",
            8,
            {"landuse": "residential"},
            0.0,
            0.0,
            80.0,
            80.0,
        )

        result = scatter_region([residential], _ANCHOR)
        centers = _scatter_centers(result)

        self.assertGreater(centers.shape[0], 0)
        self.assertTrue(np.all(centers[:, 0] >= -1.0))
        self.assertTrue(np.all(centers[:, 0] <= 81.0))
        self.assertTrue(np.all(centers[:, 1] >= -1.0))
        self.assertTrue(np.all(centers[:, 1] <= 81.0))

    def test_large_city_landuse_emits_varied_prompt_pack_themes(self):
        residential = _square_polygon(
            "landuse",
            88,
            {"landuse": "residential"},
            0.0,
            0.0,
            220.0,
            220.0,
        )

        result = scatter_region([residential], _ANCHOR)
        labels = _labels(result)
        theme_groups = [
            {"simple_cottage", "hedge_segment"},
            {
                "wooden_bench",
                "lamp_round_top",
                "wooden_direction_sign",
            },
            {
                "tree_large_round_a",
                "tree_large_pine_b",
                "flower_red_single",
                "flower_yellow_single",
            },
            {"rock_small_a", "rock_stack_c"},
            {
                "glow_crystal_cluster",
                "small_portal_stone",
                "friendly_ruin_arch",
            },
        ]
        matched = [group for group in theme_groups if group & labels]

        self.assertGreaterEqual(len(matched), 2)
        self.assertTrue(labels <= set(PlacementConfig().theme_library.assets))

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

        result = scatter_region([residential], _ANCHOR)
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

        result = scatter_region([residential], _ANCHOR)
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
        region = RegionMap([residential], _ANCHOR)
        semantic = next(
            r
            for r in region.semantic_regions
            if r.kind == SemanticKind.RESIDENTIAL
        )
        rule = BOUNDARY_RULES[SemanticKind.RESIDENTIAL]
        ctx = PlacementContext(region, PlacementConfig(), {})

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

        result = scatter_region([park, road], _ANCHOR)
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

    def test_generic_transition_fills_unlabeled_water_residential_gap(self):
        water = _square_polygon(
            "natural",
            302,
            {"natural": "water"},
            0.0,
            0.0,
            40.0,
            160.0,
        )
        residential = _square_polygon(
            "landuse",
            303,
            {"landuse": "residential"},
            100.0,
            0.0,
            180.0,
            160.0,
        )

        result = scatter_region([water, residential], _ANCHOR)
        gap_meshes = [
            mesh for mesh in result.meshes if 50.0 < mesh.center[0] < 90.0
        ]
        gap_labels = {mesh.label for mesh in gap_meshes}

        self.assertGreaterEqual(len(gap_meshes), 8)
        self.assertTrue(
            {
                "reeds_cluster",
                "rock_stack_c",
                "grass_patch_b",
                "flower_blue_single",
            }
            & gap_labels
        )

    def test_generic_region_gets_whole_tile_budget_before_feature_rules(self):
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
        cfg = PlacementConfig(max_meshes=12)

        result = scatter_region([water, residential], _ANCHOR, cfg)
        gap_meshes = [
            mesh for mesh in result.meshes if 50.0 < mesh.center[0] < 90.0
        ]

        self.assertGreaterEqual(len(gap_meshes), 4)
        self.assertTrue(
            all(
                not (0.0 <= mesh.center[0] <= 40.0)
                and not (100.0 <= mesh.center[0] <= 180.0)
                for mesh in gap_meshes
            )
        )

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

        result = scatter_region([water, residential], _ANCHOR)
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

    def test_scatter_clip_bounds_keeps_mesh_centers_inside_tile(self):
        residential = _square_polygon(
            "landuse",
            504,
            {"landuse": "residential"},
            -500.0,
            -500.0,
            500.0,
            500.0,
        )

        result = scatter_region(
            [residential],
            _ANCHOR,
            clip_bounds=(
                np.array([-40.0, -40.0], dtype=np.float64),
                np.array([40.0, 40.0], dtype=np.float64),
            ),
        )

        self.assertGreater(len(result.meshes), 0)
        for mesh in result.meshes:
            self.assertGreaterEqual(mesh.center[0], -40.0)
            self.assertLessEqual(mesh.center[0], 40.0)
            self.assertGreaterEqual(mesh.center[1], -40.0)
            self.assertLessEqual(mesh.center[1], 40.0)

    def test_water_residential_edge_emits_reeds_and_rocks(self):
        water = _square_polygon(
            "natural", 31, {"natural": "water"}, 0.0, 0.0, 40.0, 100.0
        )
        residential = _square_polygon(
            "landuse",
            32,
            {"landuse": "residential"},
            55.0,
            0.0,
            140.0,
            100.0,
        )

        result = scatter_region([water, residential], _ANCHOR)
        labels = _labels(result)

        self.assertIn("reeds_cluster", labels)
        self.assertTrue({"rock_small_a", "rock_stack_c"} & labels)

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

        a = scatter_region([residential], _ANCHOR)
        b = scatter_region([residential], _ANCHOR)

        self.assertEqual(
            [(m.label, tuple(m.center), m.size_scale, m.yaw) for m in a.meshes],
            [(m.label, tuple(m.center), m.size_scale, m.yaw) for m in b.meshes],
        )

    def test_residential_region_has_dense_trees_and_cottages(self):
        residential = _square_polygon(
            "landuse",
            601,
            {"landuse": "residential"},
            0.0,
            0.0,
            160.0,
            160.0,
        )

        result = scatter_region([residential], _ANCHOR)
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
        self.assertGreaterEqual(labels.count("simple_cottage"), 5)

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

        result = scatter_region([park], _ANCHOR)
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

        result = scatter_region([residential, building], _ANCHOR)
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

        result = scatter_region([residential], _ANCHOR)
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
            boundary_footprint = mesh_footprint(boundary)
            for prop in props:
                self.assertFalse(
                    footprints_overlap(boundary_footprint, mesh_footprint(prop))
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

        result = scatter_region([water, residential], _ANCHOR)
        gap_meshes = [
            mesh for mesh in result.meshes if 50.0 < mesh.center[0] < 170.0
        ]

        self.assertGreater(len(gap_meshes), 0)
        _assert_no_footprint_overlap(self, gap_meshes)


class RasterizeRegionLayersTest(unittest.TestCase):
    def test_cells_get_grass_road_and_dirt_by_priority(self):
        forest = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 100.0, 100.0
        )
        road = _line(
            "road", 2, {"highway": "primary"}, [(0.0, 50.0), (100.0, 50.0)]
        )
        region = RegionMap([forest, road], _ANCHOR)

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
        region = RegionMap([stream], _ANCHOR)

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
        region = RegionMap([park, road], _ANCHOR)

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
        region = RegionMap([residential], _ANCHOR)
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
        region = RegionMap([stream, road], _ANCHOR)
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

    def test_dense_tile_keeps_water_mask_above_soft_sample_resolution(self):
        min_xy, max_xy = tile_local_bounds(
            _ANCHOR,
            6_378_137.0,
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
            _ANCHOR,
            PlacementConfig(),
            [],
            fid=2,
            lod=16,
            u_idx=52952,
            v_idx=56056,
            lod_num=17,
            resolution_power=8,
            radius=6_378_137.0,
            cube_face_basis=self._CUBE_FACE_BASIS,
        )[0]
        water = tile.weights[LAYER_KIND_WATER].reshape(256, 256)

        # The optimized soft terrain pass is sampled coarsely, but hard GIS
        # water cannot use the same 8x8 nearest-neighbor blocks or shoreline
        # edges become visibly jagged.
        blocks = water.reshape(32, 8, 32, 8)
        is_upsampled_8x8 = np.all(blocks == blocks[:, :1, :, :1])
        self.assertFalse(is_upsampled_8x8)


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
                        SpawnField(
                            field_id=self.name,
                            category="vegetation",
                            region_kind=self.name,
                            shape=SpawnFieldShape(
                                points=np.zeros((1, 2), dtype=np.float64),
                                radius=1.0,
                            ),
                            seed=0,
                            spawn_types=[
                                SpawnTypeWeight(label=self.name, weight=1.0)
                            ],
                            density=1.0,
                        )
                    ],
                )

        class OrderedRule(region_rule.RegionRule):
            def policies(self, ctx, region, budget=None):
                return [RecordingPolicy("first"), RecordingPolicy("second")]

        feature = _square_polygon(
            "leisure", 901, {"leisure": "park"}, 0.0, 0.0, 10.0, 10.0
        )
        region = RegionMap([feature], _ANCHOR)
        semantic = next(
            r for r in region.semantic_regions if r.kind == SemanticKind.PARK
        )
        ctx = PlacementContext(region, PlacementConfig(), {})

        meshes, fields = OrderedRule().place(ctx, semantic)

        self.assertEqual(calls, ["first", "second"])
        self.assertEqual([mesh.label for mesh in meshes], ["first", "second"])
        self.assertEqual(
            [field.field_id for field in fields], ["first", "second"]
        )

    def test_anchor_cluster_spawn_field_uses_one_point_swept_circle_shape(self):
        park = _square_polygon(
            "leisure", 904, {"leisure": "park"}, 0.0, 0.0, 100.0, 100.0
        )

        result = scatter_region([park], _ANCHOR)
        field = next(
            field
            for field in result.spawn_fields
            if field.field_id.startswith("vegetation:904:")
        )

        self.assertEqual(field.shape.points.shape, (1, 2))
        self.assertGreater(field.shape.radius, 0.0)
        self.assertTrue(0.0 <= field.shape.points[0, 0] <= 100.0)
        self.assertTrue(0.0 <= field.shape.points[0, 1] <= 100.0)

    def test_semantic_region_rules_own_distinct_policy_sequences(self):
        from engine.location.rules import region_rule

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
        region = RegionMap([park, residential], _ANCHOR)
        ctx = PlacementContext(region, PlacementConfig(), {})
        park_region = next(
            r for r in region.semantic_regions if r.kind == SemanticKind.PARK
        )
        residential_region = next(
            r
            for r in region.semantic_regions
            if r.kind == SemanticKind.RESIDENTIAL
        )

        park_rule = REGION_RULES[SemanticKind.PARK]
        residential_rule = REGION_RULES[SemanticKind.RESIDENTIAL]
        park_policies = park_rule.policies(ctx, park_region)
        residential_policies = residential_rule.policies(
            ctx, residential_region
        )

        self.assertIsInstance(park_rule, region_rule.ParkRegionRule)
        self.assertIsInstance(
            residential_rule, region_rule.ResidentialRegionRule
        )
        self.assertNotEqual(type(park_rule), type(residential_rule))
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

    def test_rule_registries_are_loaded_from_rule_modules(self):
        boundary_module = importlib.import_module(
            "engine.location.rules.boundry_rule"
        )
        region_module = importlib.import_module(
            "engine.location.rules.region_rule"
        )
        transition_module = importlib.import_module(
            "engine.location.rules.transition_rule"
        )

        self.assertIn(
            SemanticKind.RESIDENTIAL,
            region_module.RegionRuleFactory.registered_keys(),
        )
        self.assertIn(
            SemanticKind.BUILDING,
            region_module.RegionRuleFactory.registered_keys(),
        )
        self.assertIn(
            SemanticKind.RESIDENTIAL,
            boundary_module.BoundaryRuleFactory.registered_keys(),
        )
        self.assertIn(
            frozenset((SemanticKind.PARK, SemanticKind.ROAD)),
            transition_module.TransitionRuleFactory.registered_keys(),
        )
        self.assertIsInstance(
            TRANSITION_RULES[frozenset((SemanticKind.PARK, "road"))],
            transition_module.ParkRoadTransitionRule,
        )
        self.assertIsInstance(
            REGION_RULES[SemanticKind.RESIDENTIAL],
            region_module.ResidentialRegionRule,
        )
        self.assertIsInstance(
            REGION_RULES[SemanticKind.PARK], region_module.ParkRegionRule
        )
        self.assertIsInstance(
            __import__(
                "engine.location.placement",
                fromlist=["BOUNDARY_RULES"],
            ).BOUNDARY_RULES[SemanticKind.RESIDENTIAL],
            boundary_module.ResidentialBoundaryRule,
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

        region = RegionMap([park, residential, building, water, road], _ANCHOR)

        kinds = {semantic.kind for semantic in region.semantic_regions}
        self.assertIn("park", kinds)
        self.assertIn("residential", kinds)
        self.assertIn("building", kinds)
        self.assertIn("water", kinds)
        self.assertIn("road", kinds)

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

        region = RegionMap(features, _ANCHOR)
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
        region = RegionMap([pond, road], _ANCHOR)

        kinds = {semantic.kind for semantic in region.semantic_regions}
        self.assertIn("water", kinds)
        self.assertIn("road", kinds)

        cells = np.array([[10.0, 10.0], [40.0, 20.0]])
        layers = rasterize_region_layers(region, cells)
        self.assertEqual(layers[0], LAYER_KIND_WATER)
        self.assertEqual(layers[1], LAYER_KIND_PAVEMENT)

    def test_building_tag_drives_blocker_and_building_mesh(self):
        building = _square_polygon(
            "landuse", 13, {"building": "yes"}, 0.0, 0.0, 30.0, 30.0
        )

        result = scatter_region([building], _ANCHOR)

        self.assertEqual(_scatter_centers(result).shape[0], 0)
        building_meshes = [m for m in result.meshes if m.label == "building"]
        self.assertEqual(len(building_meshes), 1)

    def test_overlapping_building_footprints_emit_one_building_mesh(self):
        building_a = _square_polygon(
            "building", 701, {"building": "yes"}, 0.0, 0.0, 12.0, 12.0
        )
        building_b = _square_polygon(
            "building", 702, {"building": "yes"}, 3.0, 3.0, 15.0, 15.0
        )

        result = scatter_region([building_a, building_b], _ANCHOR)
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

        result = scatter_region([residential, building], _ANCHOR)
        decorative = [
            mesh for mesh in result.meshes if mesh.label != "building"
        ]
        building_mesh = next(
            mesh for mesh in result.meshes if mesh.label == "building"
        )
        building_footprint = mesh_footprint(building_mesh)

        for mesh in decorative:
            self.assertFalse(
                footprints_overlap(building_footprint, mesh_footprint(mesh))
            )

    def test_dispatch_registries_use_rule_objects(self):
        transition = TRANSITION_RULES[frozenset(("park", "road"))]

        self.assertEqual(transition.transition_pair, TRANSITION_PARK_ROAD)
        self.assertTrue(hasattr(transition, "classify_layer"))
        self.assertTrue(REGION_RULES["road"].blocks_meshes())
        self.assertFalse(REGION_RULES["park"].blocks_meshes())

    def test_road_buffer_blocks_nearby_points(self):
        road = _line(
            "road", 2, {"highway": "primary"}, [(0.0, 0.0), (100.0, 0.0)]
        )
        region = RegionMap([road], _ANCHOR)

        # primary default width 14 m -> half 7 m. Point 3 m off the road is
        # blocked; point 30 m off is free.
        pts = np.array([[50.0, 3.0], [50.0, 30.0]])
        blocked = region.excluded(pts, PlacementConfig().road_safety_margin)

        self.assertTrue(blocked[0])
        self.assertFalse(blocked[1])

    def test_water_line_blocks_nearby_points(self):
        stream = _line(
            "water",
            3,
            {"waterway": "stream"},
            [(0.0, 0.0), (100.0, 0.0)],
        )
        region = RegionMap([stream], _ANCHOR)

        pts = np.array([[50.0, 1.0], [50.0, 10.0]])
        blocked = region.excluded(pts, PlacementConfig().road_safety_margin)

        self.assertTrue(blocked[0])
        self.assertFalse(blocked[1])


_ELEMENT_HEADER = (
    "type,label,category,num_limit,size_min,size_max,spacing,"
    "gender_ratio,rarity_wood,rarity_grass\n"
)


def _write(text: str, suffix: str) -> str:
    handle = tempfile.NamedTemporaryFile(
        "w", suffix=suffix, delete=False, encoding="utf-8"
    )
    handle.write(text)
    handle.close()
    return handle.name


class ConfigLoaderTest(unittest.TestCase):
    def test_example_files_load(self):
        cfg = PlacementConfig.load(
            globals_path=str(_CONFIG_DIR / "placement.yaml"),
            elements_path=str(_CONFIG_DIR / "placement_elements.csv"),
        )
        # Element tables populate the right buckets.
        self.assertEqual(len(cfg.vegetation), 4)
        self.assertEqual(len(cfg.items), 3)
        self.assertEqual(len(cfg.biomes), 4)
        oak = next(v for v in cfg.vegetation if v.label == "oak_tree")
        self.assertEqual(oak.category, "tree")
        self.assertEqual(oak.size_range, (1.8, 3.5))
        self.assertAlmostEqual(oak.rarity["wood"], 0.7)
        # Blank rarity cells are skipped, not stored as 0.
        self.assertNotIn("water", oak.rarity)
        # The example YAML mirrors the defaults, so globals are unchanged.
        self.assertEqual(cfg.layer_spacing, PlacementConfig().layer_spacing)

    def test_default_global_maps_are_loaded_from_yaml(self):
        cfg = PlacementConfig()

        self.assertEqual(cfg.landuse_biome["allotments"], "garden")
        self.assertEqual(cfg.natural_biome["wetland"], "scrub")

    def test_yaml_overrides_globals_and_maps(self):
        text = (
            "road_safety_margin: 3.0\n"
            "render_buildings: false\n"
            "building_min_footprint_m2: 30.0\n"
            "landuse_biome:\n  forest: garden\n"
        )
        cfg = PlacementConfig.from_yaml(_write(text, ".yaml"))
        self.assertEqual(cfg.road_safety_margin, 3.0)
        self.assertFalse(cfg.render_buildings)
        self.assertEqual(cfg.building_min_footprint_m2, 30.0)
        self.assertEqual(cfg.landuse_biome["forest"], "garden")

    def test_unknown_global_key_is_rejected(self):
        path = _write("road_safety_margin: 2.0\nnope: 1\n", ".yaml")
        with self.assertRaises(ValueError):
            PlacementConfig.from_yaml(path)

    def test_element_table_keys_are_not_yaml_overridable(self):
        path = _write("vegetation: []\n", ".yaml")
        with self.assertRaises(ValueError):
            PlacementConfig.from_yaml(path)

    def test_unknown_element_type_is_rejected(self):
        csv = _ELEMENT_HEADER + "creature,wolf,x,5,1,2,,,0.5,0.1\n"
        with self.assertRaises(ValueError):
            PlacementConfig.from_csv(_write(csv, ".csv"))

    def test_out_of_range_rarity_is_rejected(self):
        csv = _ELEMENT_HEADER + "item,gem,treasure,5,,,,,1.5,0.1\n"
        with self.assertRaises(ValueError):
            PlacementConfig.from_csv(_write(csv, ".csv"))

    def test_unknown_rarity_region_is_rejected(self):
        header = "type,label,category,num_limit,rarity_mars\n"
        csv = header + "item,gem,treasure,5,0.2\n"
        with self.assertRaises(ValueError):
            PlacementConfig.from_csv(_write(csv, ".csv"))

    def test_vegetation_requires_size_and_spacing(self):
        csv = _ELEMENT_HEADER + "vegetation,oak,tree,5,,,,,0.5,0.1\n"
        with self.assertRaises(ValueError):
            PlacementConfig.from_csv(_write(csv, ".csv"))

    def test_default_theme_files_load(self):
        cfg = PlacementConfig()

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
                "hedge_segment",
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
        cfg = PlacementConfig.load(asset_path=asset_path, theme_path=theme_path)
        park = _square_polygon(
            "leisure", 77, {"leisure": "park"}, 0.0, 0.0, 100.0, 100.0
        )

        result = scatter_region([park], _ANCHOR, cfg)
        labels = _labels(result)
        field = next(
            field
            for field in result.spawn_fields
            if field.region_kind == "custom_glade"
        )

        self.assertIn("custom_tree", labels)
        self.assertEqual(field.spawn_types[0].label, "custom_flower")
        self.assertEqual(field.spawn_types[0].scale_range, (0.5, 0.5))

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
        cfg = PlacementConfig.load(asset_path=asset_path, theme_path=theme_path)
        residential = _square_polygon(
            "landuse",
            78,
            {"landuse": "residential"},
            0.0,
            0.0,
            100.0,
            100.0,
        )

        result = scatter_region([residential], _ANCHOR, cfg)
        edge_field = next(
            field
            for field in result.spawn_fields
            if field.region_kind == "residential_edge"
        )
        field_labels = {entry.label for entry in edge_field.spawn_types}
        mesh_labels = {mesh.label for mesh in result.meshes}

        self.assertEqual(field_labels, {"custom_tree", "custom_grass"})
        self.assertIn("custom_fence", mesh_labels)
        self.assertIn("custom_tree", mesh_labels)
        self.assertNotIn("custom_grass", mesh_labels)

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
        cfg = PlacementConfig.load(asset_path=asset_path, theme_path=theme_path)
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

        result = scatter_region([water, residential], _ANCHOR, cfg)
        gap_field = next(
            field
            for field in result.spawn_fields
            if field.region_kind == "water_residential_gap"
        )
        custom_gap_meshes = [
            mesh for mesh in result.meshes if mesh.label == "custom_gap_mesh"
        ]

        self.assertGreater(len(custom_gap_meshes), 0)
        self.assertTrue(
            all(mesh.size_scale == 1.4 for mesh in custom_gap_meshes)
        )
        self.assertEqual(gap_field.spawn_types[0].label, "custom_gap_grass")
        self.assertEqual(gap_field.spawn_types[0].scale_range, (0.3, 0.3))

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
            PlacementConfig.load(asset_path=asset_path, theme_path=theme_path)

    def test_vegetation_table_drives_scatter(self):
        # A CSV vegetation row replaces the default tree/plant species: the
        # scatter emits that label with a uniform (cube) size.
        row = "vegetation,oak,tree,9999,2.0,4.0,5.0,,0.9,0.5\n"
        cfg = PlacementConfig.from_csv(_write(_ELEMENT_HEADER + row, ".csv"))
        forest = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 100.0, 100.0
        )
        result = scatter_region([forest], _ANCHOR, cfg)

        oaks = [m for m in result.meshes if m.label == "oak"]
        self.assertGreater(len(oaks), 0)
        # Default tree/plant species are gone (replaced by the CSV table).
        self.assertNotIn("tree", {m.label for m in result.meshes})
        m = oaks[0]
        self.assertTrue(2.0 <= m.size_scale <= 4.0)


if __name__ == "__main__":
    unittest.main()

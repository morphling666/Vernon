import math
import tempfile
import unittest
from pathlib import Path

import numpy as np
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement import (
    LAYER_KIND_DIRT,
    LAYER_KIND_GRASS,
    LAYER_KIND_PAVEMENT,
    LAYER_KIND_WATER,
    REGION_RULES,
    TRANSITION_PARK_ROAD,
    TRANSITION_RULES,
    PlacementConfig,
    RegionMap,
    rasterize_region_layer_details,
    rasterize_region_layers,
    scatter_region,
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


_SCATTER_LABELS = {"tree", "plant"}


def _scatter_centers(result) -> np.ndarray:
    """Centers of the ambient vegetation scatter only (no heroes/buildings)."""
    pts = [
        [m.center[0], m.center[1]]
        for m in result.meshes
        if m.label in _SCATTER_LABELS
    ]
    return np.array(pts) if pts else np.zeros((0, 2))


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

    def test_layers_include_grass_and_road_classes(self):
        forest = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 100.0, 100.0
        )
        road = _line(
            "road", 2, {"highway": "residential"}, [(0.0, 50.0), (100.0, 50.0)]
        )

        result = scatter_region([forest, road], _ANCHOR)

        labels = {label for label, _, _ in result.layer_polygons.polygons}
        self.assertIn("grass", labels)
        self.assertIn("sidewalk", labels)
        # Every polygon is an (N, 2) ENU ring with at least a triangle.
        for _, priority, ring in result.layer_polygons.polygons:
            self.assertEqual(ring.shape[1], 2)
            self.assertGreaterEqual(ring.shape[0], 3)
            self.assertIn(priority, (1, 2, 3))
        # Road must out-prioritize grass so pavement wins on overlap.
        grass_prio = next(
            p
            for label, p, _ in result.layer_polygons.polygons
            if label == "grass"
        )
        road_prio = next(
            p
            for label, p, _ in result.layer_polygons.polygons
            if label == "sidewalk"
        )
        self.assertGreater(road_prio, grass_prio)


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

    def test_empty_cells_returns_empty(self):
        region = RegionMap([], _ANCHOR)
        kinds = rasterize_region_layers(region, np.zeros((0, 2)))
        self.assertEqual(kinds.shape[0], 0)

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


class RegionMapTest(unittest.TestCase):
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

    def test_loaded_config_drives_scatter(self):
        # A config loaded from the example files still scatters a forest.
        cfg = PlacementConfig.load(
            globals_path=str(_CONFIG_DIR / "placement.yaml")
        )
        forest = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 100.0, 100.0
        )
        result = scatter_region([forest], _ANCHOR, cfg)
        self.assertGreater(_scatter_centers(result).shape[0], 0)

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

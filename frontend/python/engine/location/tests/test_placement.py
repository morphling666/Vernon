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
    PlacementConfig,
    RegionMap,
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

    def test_building_renders_but_grows_no_vegetation(self):
        building = _square_polygon(
            "building", 2, {"building": "yes"}, 0.0, 0.0, 50.0, 50.0
        )

        result = scatter_region([building], _ANCHOR)

        # No tree/plant scatter (nothing plantable), but the footprint itself
        # becomes one extruded box mesh.
        self.assertEqual(_scatter_centers(result).shape[0], 0)
        building_meshes = [m for m in result.meshes if m.label == "building"]
        self.assertEqual(len(building_meshes), 1)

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


class RegionMapTest(unittest.TestCase):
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


class PoiLayerTest(unittest.TestCase):
    def test_prominent_feature_is_promoted_over_a_small_one(self):
        big = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 120.0, 120.0
        )
        small = _square_polygon(
            "leisure", 2, {"leisure": "garden"}, 300.0, 300.0, 312.0, 312.0
        )
        cfg = PlacementConfig(max_landmarks_per_region=1)

        pois = scatter_region([big, small], _ANCHOR, cfg).pois

        self.assertEqual(len(pois.landmarks), 1)
        self.assertEqual(pois.landmarks[0].landmark_id, 1)
        self.assertEqual(pois.landmarks[0].archetype, "grove")
        self.assertFalse(pois.landmarks[0].synthetic)

    def test_landmarks_respect_min_spacing(self):
        forest_a = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 100.0, 100.0
        )
        # Centroid 40 m from forest_a's (within the 90 m default spacing).
        near = _square_polygon(
            "landuse", 2, {"landuse": "forest"}, 40.0, 0.0, 140.0, 100.0
        )
        # Centroid 200 m away (well outside spacing).
        far = _square_polygon(
            "landuse", 3, {"landuse": "forest"}, 200.0, 0.0, 300.0, 100.0
        )

        near_pois = scatter_region([forest_a, near], _ANCHOR).pois
        far_pois = scatter_region([forest_a, far], _ANCHOR).pois

        self.assertEqual(len(near_pois.landmarks), 1)
        self.assertEqual(len(far_pois.landmarks), 2)

    def test_synthetic_landmark_when_region_is_landmark_poor(self):
        # A small grass patch: a candidate, but below the prominence floor.
        grass = _square_polygon(
            "landuse", 7, {"landuse": "grass"}, 0.0, 0.0, 20.0, 20.0
        )

        pois = scatter_region([grass], _ANCHOR, region_seed=5).pois

        self.assertEqual(len(pois.landmarks), 1)
        self.assertTrue(pois.landmarks[0].synthetic)
        self.assertEqual(pois.landmarks[0].archetype, "grove")
        # A den spawn zone always accompanies a landmark.
        dens = [z for z in pois.spawn_zones if z.kind == "den"]
        self.assertEqual(len(dens), 1)

    def test_pois_are_deterministic(self):
        grass = _square_polygon(
            "landuse", 7, {"landuse": "grass"}, 0.0, 0.0, 24.0, 24.0
        )

        a = scatter_region([grass], _ANCHOR, region_seed=777).pois
        b = scatter_region([grass], _ANCHOR, region_seed=777).pois

        self.assertEqual(
            [lm.landmark_id for lm in a.landmarks],
            [lm.landmark_id for lm in b.landmarks],
        )
        for la, lb in zip(a.landmarks, b.landmarks, strict=True):
            np.testing.assert_array_equal(la.center, lb.center)
        self.assertEqual(len(a.spawn_zones), len(b.spawn_zones))

    def test_building_footprint_becomes_oriented_box(self):
        # 40 m (east) x 10 m (north) footprint with 3 levels.
        building = _square_polygon(
            "building",
            9,
            {"building": "yes", "building:levels": "3"},
            0.0,
            0.0,
            40.0,
            10.0,
        )

        result = scatter_region([building], _ANCHOR)
        boxes = [m for m in result.meshes if m.label == "building"]

        self.assertEqual(len(boxes), 1)
        extents = sorted([boxes[0].length, boxes[0].width])
        self.assertAlmostEqual(extents[0], 10.0, delta=0.5)
        self.assertAlmostEqual(extents[1], 40.0, delta=0.5)
        self.assertAlmostEqual(boxes[0].height, 9.0, delta=0.01)

    def test_beacons_and_dens_stay_off_roads(self):
        forest = _square_polygon(
            "landuse", 1, {"landuse": "forest"}, 0.0, 0.0, 100.0, 100.0
        )
        # Road through the forest centroid, where the grove would land.
        road = _line(
            "road", 2, {"highway": "primary"}, [(0.0, 50.0), (100.0, 50.0)]
        )
        region = RegionMap([forest, road], _ANCHOR)
        margin = PlacementConfig().road_safety_margin

        pois = scatter_region([forest, road], _ANCHOR).pois

        self.assertGreaterEqual(len(pois.landmarks), 1)
        for lm in pois.landmarks:
            if lm.archetype == "shrine":
                continue
            blocked = region.excluded(lm.center.reshape(1, 2), margin)[0]
            self.assertFalse(blocked, f"landmark {lm.archetype} on a road")
        for zone in pois.spawn_zones:
            if zone.kind != "den":
                continue
            blocked = region.excluded(zone.center.reshape(1, 2), margin)[0]
            self.assertFalse(blocked, "den center on a road")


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
        self.assertEqual(cfg.archetype_hero["grove"][0], "hero_tree")

    def test_yaml_overrides_globals_and_maps(self):
        text = (
            "road_safety_margin: 3.0\n"
            "render_buildings: false\n"
            "ambient_radius_range: [3.0, 7.0]\n"
            "biome_type_weight:\n  wood: 0.5\n"
        )
        cfg = PlacementConfig.from_yaml(_write(text, ".yaml"))
        self.assertEqual(cfg.road_safety_margin, 3.0)
        self.assertFalse(cfg.render_buildings)
        self.assertEqual(cfg.ambient_radius_range, (3.0, 7.0))
        self.assertEqual(cfg.biome_type_weight["wood"], 0.5)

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
        self.assertEqual(m.length, m.height)
        self.assertEqual(m.width, m.height)
        self.assertTrue(2.0 <= m.height <= 4.0)


if __name__ == "__main__":
    unittest.main()

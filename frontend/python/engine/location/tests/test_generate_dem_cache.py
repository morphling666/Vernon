import tempfile
import unittest
from pathlib import Path

import numpy as np
from engine.location.scripts.generate_dem_cache import (
    copernicus_dem_tile_id,
    copernicus_dem_tile_url,
    dem_heightmap_path,
    expand_tile_to_lod,
    sample_heightmap_from_points,
    tile_sample_points,
)
from engine.scene.planet import Planet, TileIndex


class FakeDemSampler:
    def sample_many(self, lon_lat_points):
        return [(1000.0 * lat) + lon for lon, lat in lon_lat_points]


class GenerateDemCacheTest(unittest.TestCase):
    def test_copernicus_dem_tile_id_uses_floor_degree_tile(self):
        self.assertEqual(
            copernicus_dem_tile_id(31.23, 121.47),
            "Copernicus_DSM_COG_10_N31_00_E121_00_DEM",
        )
        self.assertEqual(
            copernicus_dem_tile_id(-1.2, -77.9),
            "Copernicus_DSM_COG_10_S02_00_W078_00_DEM",
        )

    def test_copernicus_dem_tile_url_points_to_public_geotiff(self):
        tile_id = "Copernicus_DSM_COG_10_N31_00_E121_00_DEM"

        self.assertEqual(
            copernicus_dem_tile_url(tile_id),
            "https://copernicus-dem-30m.s3.amazonaws.com/"
            "Copernicus_DSM_COG_10_N31_00_E121_00_DEM/"
            "Copernicus_DSM_COG_10_N31_00_E121_00_DEM.tif",
        )

    def test_expand_lod13_tile_to_lod16_children(self):
        source = TileIndex(fid=2, lod=13, u_idx=10, v_idx=20, k_idx=0)

        children = expand_tile_to_lod(source, target_lod=16)

        self.assertEqual(len(children), 64)
        self.assertEqual(children[0], TileIndex(2, 16, 80, 160, 0))
        self.assertEqual(children[-1], TileIndex(2, 16, 87, 167, 0))
        self.assertEqual(len(children), len(set(children)))

    def test_dem_heightmap_path_uses_face_folder_and_tile_name(self):
        tile = TileIndex(fid=3, lod=16, u_idx=123, v_idx=456, k_idx=0)

        with tempfile.TemporaryDirectory() as temp_dir:
            self.assertEqual(
                dem_heightmap_path(Path(temp_dir), tile),
                Path(temp_dir) / "face3" / "lod16_u123_v456.npy",
            )

    def test_tile_sample_points_returns_cell_centers_inside_bbox(self):
        tile = TileIndex(fid=0, lod=3, u_idx=4, v_idx=4, k_idx=0)

        points = tile_sample_points(tile, resolution=4)

        self.assertEqual(len(points), 16)
        min_lon, min_lat, max_lon, max_lat = Planet.tile_latlon_bbox(tile)
        for lon, lat in points:
            self.assertGreaterEqual(lon, min_lon)
            self.assertLessEqual(lon, max_lon)
            self.assertGreaterEqual(lat, min_lat)
            self.assertLessEqual(lat, max_lat)

    def test_sample_heightmap_from_points_returns_float32_grid(self):
        lon_lat_points = [
            (120.0, 30.0),
            (121.0, 30.0),
            (120.0, 31.0),
            (121.0, 31.0),
        ]

        heights = sample_heightmap_from_points(
            lon_lat_points,
            resolution=2,
            sampler=FakeDemSampler(),
        )

        self.assertEqual(heights.dtype, np.float32)
        np.testing.assert_allclose(
            heights,
            np.array(
                [
                    [30120.0, 30121.0],
                    [31120.0, 31121.0],
                ],
                dtype=np.float32,
            ),
        )


if __name__ == "__main__":
    unittest.main()

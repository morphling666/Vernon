import unittest

import numpy as np
from engine.location.osm_gis import GlobalPosition
from engine.scene.planet import Planet, TileIndex


class TileGeoTest(unittest.TestCase):
    """Cube-sphere tile <-> lat/lon helpers (static math on `Planet`).

    The tile a GPS lives in must have a lat/lon bbox containing that GPS,
    and neighbour lookup must work inland and across cube-face seams.
    """

    def _assert_gps_in_tile_bbox(self, lat, lon, lod):
        anchor = GlobalPosition(lat, lon, 0.0)
        tile = Planet.get_tile_index(anchor, lod)
        self.assertEqual(tile.lod, lod)
        min_lon, min_lat, max_lon, max_lat = Planet.tile_latlon_bbox(tile)
        self.assertGreaterEqual(lat, min_lat)
        self.assertLessEqual(lat, max_lat)
        self.assertGreaterEqual(lon, min_lon)
        self.assertLessEqual(lon, max_lon)

    def test_tile_bbox_contains_gps(self):
        for lat, lon in [
            (30.0, 120.0),
            (-33.86, 151.21),
            (51.5, -0.12),
            (0.0, 0.0),
        ]:
            with self.subTest(lat=lat, lon=lon):
                self._assert_gps_in_tile_bbox(lat, lon, lod=13)

    def test_finer_lod_yields_smaller_bbox(self):
        anchor = GlobalPosition(30.0, 120.0, 0.0)

        def span(lod):
            tile = Planet.get_tile_index(anchor, lod)
            min_lon, min_lat, max_lon, max_lat = Planet.tile_latlon_bbox(tile)
            return (max_lon - min_lon) + (max_lat - min_lat)

        self.assertLess(span(14), span(12))

    def test_interior_neighbor_tiles_are_distinct_adjacent_same_face(self):
        center = Planet.get_tile_index(GlobalPosition(30.0, 120.0, 0.0), 13)
        neighbors = Planet.get_neighbor_tile_indices(center)

        self.assertNotIn(center, neighbors)
        self.assertEqual(len(neighbors), len(set(neighbors)))
        # A full 3x3 ring minus the center -> 8 well inside a face.
        self.assertEqual(len(neighbors), 8)
        for tile in neighbors:
            self.assertEqual(tile.fid, center.fid)
            self.assertLessEqual(abs(tile.u_idx - center.u_idx), 1)
            self.assertLessEqual(abs(tile.v_idx - center.v_idx), 1)

    def test_neighbor_tiles_cross_cube_face_seam(self):
        # lon just under 45 deg sits on face +X right at its +Y seam (x ~= y),
        # so the eastward neighbours must live on a different face.
        center = Planet.get_tile_index(GlobalPosition(0.0, 44.999, 0.0), 13)
        neighbors = Planet.get_neighbor_tile_indices(center)

        self.assertNotIn(center, neighbors)
        self.assertEqual(len(neighbors), len(set(neighbors)))
        self.assertGreaterEqual(len(neighbors), 5)
        faces = {tile.fid for tile in neighbors}
        self.assertIn(center.fid, faces)
        self.assertTrue(
            faces - {center.fid}, "expected at least one cross-face neighbour"
        )

    def test_cube_face_to_xyz_inverts_map_to_tile(self):
        # A cube-face center (a=b=0) maps to the face normal; map_to_tile of
        # that direction must return the same face.
        for face in range(6):
            direction = Planet.cube_face_to_xyz(face, 0.0, 0.0)
            direction = direction / np.linalg.norm(direction)
            self.assertEqual(Planet.direction_to_face(direction), face)


class TileIndexGeoTest(unittest.TestCase):
    def test_tile_latlon_bbox_accepts_tile_index(self):
        tile = TileIndex(fid=0, lod=3, u_idx=4, v_idx=4, k_idx=0)

        min_lon, min_lat, max_lon, max_lat = Planet.tile_latlon_bbox(tile)

        self.assertLessEqual(min_lon, max_lon)
        self.assertLessEqual(min_lat, max_lat)

    def test_neighbor_tile_indices_accepts_tile_index(self):
        tile = TileIndex(fid=0, lod=3, u_idx=4, v_idx=4, k_idx=0)

        neighbors = Planet.get_neighbor_tile_indices(tile)

        self.assertNotIn(tile, neighbors)
        self.assertEqual(len(neighbors), len(set(neighbors)))
        self.assertEqual(len(neighbors), 8)


if __name__ == "__main__":
    unittest.main()

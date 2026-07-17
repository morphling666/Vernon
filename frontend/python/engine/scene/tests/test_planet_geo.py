import unittest

import numpy as np
from engine.location.osm_gis import GlobalPosition
from engine.scene.planet import Planet, TileIndex


class ChunkGeoTest(unittest.TestCase):
    """Cube-sphere chunk <-> lat/lon helpers (pure static math, no native lib).

    These verify the Part-A fetch primitive: the coarse chunk a GPS lives in,
    and that chunk's lat/lon bbox must contain the GPS (round-trip).
    """

    def _assert_gps_in_chunk_bbox(self, lat, lon, lod):
        anchor = GlobalPosition(lat, lon, 0.0)
        fid, lod_out, u_idx, v_idx = Planet.coarse_chunk(anchor, lod)
        self.assertEqual(lod_out, lod)
        min_lon, min_lat, max_lon, max_lat = Planet.chunk_latlon_bbox(
            fid, lod, u_idx, v_idx
        )
        self.assertGreaterEqual(lat, min_lat)
        self.assertLessEqual(lat, max_lat)
        self.assertGreaterEqual(lon, min_lon)
        self.assertLessEqual(lon, max_lon)

    def test_coarse_chunk_bbox_contains_gps(self):
        for lat, lon in [
            (30.0, 120.0),
            (-33.86, 151.21),
            (51.5, -0.12),
            (0.0, 0.0),
        ]:
            with self.subTest(lat=lat, lon=lon):
                self._assert_gps_in_chunk_bbox(lat, lon, lod=13)

    def test_finer_lod_yields_smaller_or_equal_bbox(self):
        lat, lon = 30.0, 120.0
        anchor = GlobalPosition(lat, lon, 0.0)

        def span(lod):
            fid, _, u, v = Planet.coarse_chunk(anchor, lod)
            min_lon, min_lat, max_lon, max_lat = Planet.chunk_latlon_bbox(
                fid, lod, u, v
            )
            return (max_lon - min_lon) + (max_lat - min_lat)

        self.assertLess(span(14), span(12))

    def test_interior_neighbor_chunks_are_distinct_adjacent_same_face(self):
        anchor = GlobalPosition(30.0, 120.0, 0.0)
        center = Planet.coarse_chunk(anchor, 13)
        neighbors = Planet.neighbor_coarse_chunks(anchor, 13)

        self.assertNotIn(center, neighbors)
        self.assertEqual(len(neighbors), len(set(neighbors)))
        # A full 3x3 ring minus the center -> 8 well inside a face.
        self.assertEqual(len(neighbors), 8)

        cfid, _, cu, cv = center
        for n_fid, _, nu, nv in neighbors:
            self.assertEqual(n_fid, cfid)  # same face inland
            self.assertLessEqual(abs(nu - cu), 1)
            self.assertLessEqual(abs(nv - cv), 1)

    def test_neighbor_chunks_cross_cube_face_seam(self):
        # lon just under 45 deg sits on face +X right at its +Y seam (x ~= y),
        # so the eastward neighbours must live on a different face.
        anchor = GlobalPosition(0.0, 44.999, 0.0)
        center = Planet.coarse_chunk(anchor, 13)
        neighbors = Planet.neighbor_coarse_chunks(anchor, 13)

        self.assertNotIn(center, neighbors)
        self.assertEqual(len(neighbors), len(set(neighbors)))
        self.assertGreaterEqual(len(neighbors), 5)
        faces = {n[0] for n in neighbors}
        self.assertIn(center[0], faces)  # some neighbours share the face
        self.assertTrue(
            faces - {center[0]}, "expected at least one cross-face neighbour"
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

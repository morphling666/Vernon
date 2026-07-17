import unittest

from engine.location.osm_gis import GISFeature
from engine.location.region_cache import OsmRegionDbService


class FakeCursor:
    def __init__(self, row):
        self._row = row

    def fetchone(self):
        return self._row


class FakeDbConnection:
    def __init__(self, rows=None):
        self.rows = rows or {}
        self.closed = False
        self.queries = []

    def execute(self, sql, args=()):
        self.queries.append((sql, args))
        cache_key = args[0]
        features = self.rows.get(cache_key)
        return FakeCursor(None if features is None else (features,))

    def close(self):
        self.closed = True


class GISFeatureSerializeTest(unittest.TestCase):
    def test_polygon_feature_round_trips_through_dict(self):
        feature = GISFeature(
            kind="building",
            osm_type="way",
            osm_id=42,
            tags={"building": "yes"},
            geometry_type="polygon",
            coordinates=[(30.0, 120.0), (30.0, 120.1), (30.1, 120.1)],
        )

        restored = GISFeature.from_dict(feature.to_dict())

        self.assertEqual(restored, feature)

    def test_multipolygon_feature_round_trips_through_dict(self):
        feature = GISFeature(
            kind="water",
            osm_type="relation",
            osm_id=7,
            tags={"natural": "water"},
            geometry_type="multipolygon",
            coordinates=[
                [(0.0, 0.0), (0.0, 1.0), (1.0, 1.0)],
                [(2.0, 2.0), (2.0, 3.0), (3.0, 3.0)],
            ],
        )

        restored = GISFeature.from_dict(feature.to_dict())

        self.assertEqual(restored, feature)


class OsmRegionDbServiceTest(unittest.TestCase):
    def test_loads_precomputed_tile_from_database(self):
        feature = GISFeature(
            kind="road",
            osm_type="way",
            osm_id=7,
            tags={"highway": "residential"},
            geometry_type="line",
            coordinates=[(30.0, 120.0), (30.01, 120.01)],
        )
        connection = FakeDbConnection(
            {"face0_lod13_u1_v2": [feature.to_dict()]}
        )
        service = OsmRegionDbService(connection)

        result = service.features_for_tile("face0_lod13_u1_v2")

        self.assertTrue(result.was_cached)
        self.assertEqual(result.cache_key, "face0_lod13_u1_v2")
        self.assertEqual(result.features, [feature])

    def test_missing_database_tile_returns_empty_result(self):
        service = OsmRegionDbService(FakeDbConnection())

        result = service.features_for_tile("face0_lod13_u9_v9")

        self.assertFalse(result.was_cached)
        self.assertEqual(result.features, [])


if __name__ == "__main__":
    unittest.main()

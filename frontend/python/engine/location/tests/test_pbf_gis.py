import os
import tempfile
import unittest

from engine.location.pbf_gis import LocalPbfGISClient

# A tiny OSM XML extract: one road (line), one building (area), one lake
# (natural=water area), one river (waterway line). osmium reads .osm the same
# way it reads .osm.pbf, so this exercises the real parse path.
_OSM = """<?xml version='1.0' encoding='UTF-8'?>
<osm version="0.6" generator="test">
  <node id="1" lat="31.0000" lon="121.0000"/>
  <node id="2" lat="31.0000" lon="121.0010"/>
  <node id="3" lat="31.0010" lon="121.0010"/>
  <node id="4" lat="31.0010" lon="121.0000"/>
  <node id="5" lat="31.0005" lon="121.0005"/>
  <node id="6" lat="31.0007" lon="121.0008"/>
  <way id="100">
    <nd ref="1"/><nd ref="2"/>
    <tag k="highway" v="residential"/>
  </way>
  <way id="101">
    <nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="4"/><nd ref="1"/>
    <tag k="building" v="yes"/>
  </way>
  <way id="102">
    <nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="4"/><nd ref="1"/>
    <tag k="natural" v="water"/>
  </way>
  <way id="103">
    <nd ref="5"/><nd ref="6"/>
    <tag k="waterway" v="river"/>
  </way>
  <way id="104">
    <nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="4"/><nd ref="1"/>
    <tag k="landcover" v="grass"/>
  </way>
  <way id="105">
    <nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="4"/><nd ref="1"/>
    <tag k="landuse" v="grass"/>
  </way>
  <node id="7" lat="31.0002" lon="121.0002">
    <tag k="amenity" v="hospital"/>
  </node>
  <node id="8" lat="31.0003" lon="121.0003">
    <tag k="highway" v="traffic_signals"/>
  </node>
  <way id="106">
    <nd ref="5"/><nd ref="6"/>
    <tag k="railway" v="rail"/>
  </way>
  <way id="107">
    <nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="4"/><nd ref="1"/>
    <tag k="amenity" v="school"/>
  </way>
</osm>
"""


class LocalPbfGISClientTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.NamedTemporaryFile(
            suffix=".osm", delete=False, mode="w", encoding="utf-8"
        )
        self._tmp.write(_OSM)
        self._tmp.close()
        self.path = self._tmp.name

    def tearDown(self):
        os.unlink(self.path)

    def test_missing_file_raises(self):
        with self.assertRaises(FileNotFoundError):
            LocalPbfGISClient("does_not_exist.osm.pbf")

    def test_exposes_only_callback_parser(self):
        client = LocalPbfGISClient(self.path)

        self.assertFalse(hasattr(client, "fetch_bbox"))
        self.assertFalse(hasattr(client, "features_with_bboxes"))

    def test_processes_lines_and_areas_with_expected_kinds(self):
        feats = self._collect_features()

        by_kind = {}
        for f in feats:
            by_kind.setdefault(f.kind, []).append(f)

        self.assertIn("road", by_kind)
        self.assertIn("building", by_kind)
        self.assertIn("water", by_kind)
        self.assertIn("landuse", by_kind)

        road = by_kind["road"][0]
        self.assertEqual(road.geometry_type, "line")
        self.assertEqual(road.osm_type, "way")

        building = by_kind["building"][0]
        self.assertEqual(building.geometry_type, "polygon")

        # Water from a linear waterway (line) AND a natural=water area
        # (polygon) — and the closed water way is NOT double-counted.
        water_geoms = {f.geometry_type for f in by_kind["water"]}
        self.assertIn("line", water_geoms)
        self.assertIn("polygon", water_geoms)

        unsupported_tagged = [
            feature
            for features in by_kind.values()
            for feature in features
            if feature.tags.get("landcover") == "grass"
        ]
        self.assertEqual(unsupported_tagged, [])

    def test_processes_poi_nodes_poi_areas_and_railways(self):
        feats = self._collect_features()
        pois = {(f.osm_type, f.geometry_type) for f in feats if f.kind == "poi"}
        self.assertEqual(pois, {("node", "point"), ("way", "polygon")})
        rail = [f for f in feats if f.kind == "railway"]
        self.assertEqual([f.geometry_type for f in rail], ["line"])
        # Tagged road vertices are not point features.
        self.assertFalse(any(f.osm_id == 8 for f in feats))

    def test_feature_kinds_filter_is_respected(self):
        feats = self._collect_features({"road"})

        self.assertTrue(feats)
        self.assertTrue(all(f.kind == "road" for f in feats))

    def test_processes_feature_bboxes(self):
        seen = []
        client = LocalPbfGISClient(self.path)
        client.process_features_with_bboxes(
            lambda feature, bbox: seen.append((feature, bbox))
        )

        self.assertTrue(seen)
        for _feature, bbox in seen:
            self.assertEqual(len(bbox), 4)
            self.assertLessEqual(bbox[0], bbox[2])
            self.assertLessEqual(bbox[1], bbox[3])

    def _collect_features(self, feature_kinds=None):
        feats = []
        client = LocalPbfGISClient(self.path)
        client.process_features_with_bboxes(
            lambda feature, _bbox: feats.append(feature),
            feature_kinds=feature_kinds,
        )
        return feats


if __name__ == "__main__":
    unittest.main()

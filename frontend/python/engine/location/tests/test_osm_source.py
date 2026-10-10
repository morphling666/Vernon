import gzip
from pathlib import Path

import numpy as np
import pytest
from engine.location.osm_gis import GISFeature, classify_osm_feature
from engine.location.osm_source import (
    FixtureTileStore,
    OsmTileSource,
    convert_features,
    register_osm_sources,
    tile_key,
    tiles_for_cells,
    write_fixture_tile,
)
from engine.pcg.context import DEFAULT_ACCESS_POLICY, build_context
from engine.pcg.domains.planet import PlanetDomain
from engine.pcg.feature import Capability, GeomType
from engine.pcg.grid import CellKey, cells_of
from engine.pcg.tools.inspector import context_stats, render_context
from engine.pcg.world import WorldConfigError, WorldFactories, load_world

ASSETS = Path(__file__).resolve().parent / "assets" / "pcg"
PLANET = PlanetDomain(6_371_000.0, 17)
GOLDEN_PARTITIONS = (
    "s2_l13_u6561_v6978",
    "s2_l13_u6604_v7009",
    "s2_l13_u6605_v7008",
    "s2_l13_u6606_v7009",
    "s2_l13_u6611_v7008",
)


def _factories() -> WorldFactories:
    return register_osm_sources(WorldFactories())


def _record(osm_id, kind, geom, coords, **tags) -> GISFeature:
    return GISFeature(kind, "way", osm_id, tags, geom, coords)


class FakeStore:
    def __init__(self, tiles):
        self.tiles = tiles
        self.loads = 0

    @property
    def store_id(self):
        return "fake"

    def digests(self, keys):
        return {
            k: str(hash(repr(self.tiles[k]))) for k in keys if k in self.tiles
        }

    def load(self, keys):
        self.loads += 1
        return {k: self.tiles[k] for k in keys if k in self.tiles}


def _tile_of(lat, lon) -> CellKey:
    q = PLANET.latlon_to_canonical(np.array([lat]), np.array([lon]))
    return cells_of(q, 13)[0]


class TestClassify:
    def test_terrain_kinds_win_then_railway_then_poi(self):
        assert classify_osm_feature(
            {"building": "yes", "amenity": "hospital"}
        ) == ("building")
        assert classify_osm_feature({"railway": "rail"}) == "railway"
        assert classify_osm_feature({"amenity": "school"}) == "poi"
        assert classify_osm_feature({"name": "x"}) is None


class TestConvert:
    def test_geometry_types_and_ids(self):
        records = [
            _record(1, "road", "line", [(31.0, 121.0), (31.001, 121.0)]),
            GISFeature(
                "poi", "node", 2, {"amenity": "cafe"}, "point", [(31.0, 121.0)]
            ),
            _record(
                3,
                "landuse",
                "multipolygon",
                [
                    [
                        (31.0, 121.0),
                        (31.0, 121.001),
                        (31.001, 121.0),
                        (31.0, 121.0),
                    ],
                    [(31.01, 121.0), (31.01, 121.001), (31.011, 121.0)],
                ],
                landuse="grass",
            ),
            _record(4, "road", "line", [(31.0, 121.0)]),
            _record(5, "building", "polygon", [(31.0, 121.0), (31.0, 121.1)]),
        ]
        features = convert_features(records, PLANET.latlon_to_canonical)
        by_id = {f.source_id: f for f in features}
        assert sorted(by_id) == [
            "osm:node/2",
            "osm:way/1",
            "osm:way/3",
            "osm:way/4",
        ]
        assert by_id["osm:way/4"].geom_type == GeomType.POINT
        multi = by_id["osm:way/3"]
        assert multi.ring_offsets.tolist() == [0, 4]
        assert [r.shape[0] for r in multi.rings()] == [4, 3]
        back = PLANET.canonical_to_latlon(by_id["osm:node/2"].q)
        assert np.allclose(back, [[31.0, 121.0]], atol=1e-6)


class TestTiles:
    def test_cells_map_to_tiles(self):
        tile = CellKey(2, 13, 6606, 7009)
        assert tile_key(tile) == "face2_lod13_u6606_v7009"
        assert tiles_for_cells(
            [CellKey(2, 15, 6606 * 4 + 3, 7009 * 4)], 13
        ) == [tile]
        assert len(tiles_for_cells([CellKey(2, 11, 1651, 1752)], 13)) == 16
        with pytest.raises(ValueError, match="spans"):
            tiles_for_cells([CellKey(2, 5, 0, 0)], 13)

    def test_tile_source_dedupes_caches_and_hashes(self):
        tile = _tile_of(31.2397, 121.4998)
        lat, lon = PLANET.canonical_to_latlon(tile.center_q())[0]
        shared = _record(
            7,
            "road",
            "line",
            [(lat, lon), (lat + 0.0001, lon)],
            highway="footway",
        ).to_dict()
        other = _record(
            8,
            "road",
            "line",
            [(lat, lon), (lat, lon + 0.0001)],
            highway="footway",
        ).to_dict()
        neighbor = CellKey(tile.space, 13, tile.u + 1, tile.v)
        store = FakeStore(
            {tile_key(tile): [other, shared], tile_key(neighbor): [shared]}
        )
        source = OsmTileSource(store, PLANET)
        cells = [tile, neighbor]
        ids = [f.source_id for f in source.features(cells)]
        assert ids == ["osm:way/7", "osm:way/8"]
        source.features(cells)
        assert store.loads == 1
        before = source.inputs_hash(cells)
        store.tiles[tile_key(tile)] = [shared]
        assert source.inputs_hash(cells) != before
        assert [f.source_id for f in source.features(cells)] == ["osm:way/7"]
        assert store.loads == 2


class TestFixtureStore:
    def test_round_trip_is_deterministic(self, tmp_path):
        records = [
            _record(1, "road", "line", [(31.0, 121.0), (31.1, 121.0)]).to_dict()
        ]
        path = write_fixture_tile(tmp_path, "face2_lod13_u1_v2", records)
        first = path.read_bytes()
        write_fixture_tile(tmp_path, "face2_lod13_u1_v2", records)
        assert path.read_bytes() == first
        assert gzip.decompress(first).startswith(b"[")
        store = FixtureTileStore(tmp_path)
        assert store.load(["face2_lod13_u1_v2", "missing"]) == {
            "face2_lod13_u1_v2": records
        }
        assert set(store.digests(["face2_lod13_u1_v2", "missing"])) == {
            "face2_lod13_u1_v2"
        }


class TestFlatTown:
    @pytest.fixture(scope="class")
    def world(self):
        return load_world(ASSETS / "flat_town.yaml", _factories(), None)

    def test_features_and_layers(self, world):
        partition = CellKey(0, 2, 1, 1)
        ctx = build_context(world, partition)
        ids = {f.source_id for f in ctx.features}
        assert "file:flat_town:node/80" in ids
        assert "file:flat_town:way/104" in ids
        assert ctx.pois.select(DEFAULT_ACCESS_POLICY.rules[0].query).size == 1
        roads = ctx.roads
        roads.validate()
        labels = roads.walkable_components()
        # Street and footway share only an interior node, yet form one
        # component; motorway and private service road are not walkable.
        assert len(set(labels[labels >= 0].tolist())) == 1
        assert int(np.count_nonzero(~roads.walkable)) == 2

    def test_mask_covers_hospital_and_school(self, world):
        ctx = build_context(world, CellKey(0, 2, 1, 1))
        hospital = ctx.pois.select(DEFAULT_ACCESS_POLICY.rules[0].query)
        school = ctx.pois.select(DEFAULT_ACCESS_POLICY.rules[1].query)
        assert hospital.size == 1 and school.size == 1
        reasons = ctx.access.reasons(ctx.pois.en[[hospital[0], school[0]]])
        assert reasons == ["access_mask:healthcare", "access_mask:education"]

    def test_out_of_extent_data_is_rejected(self, tmp_path):
        text = (ASSETS / "flat_town.yaml").read_text(encoding="utf-8")
        (tmp_path / "flat_town.osm").write_bytes(
            (ASSETS / "flat_town.osm").read_bytes()
        )
        (tmp_path / "w.yaml").write_text(
            text.replace("length_m: 2048.0", "length_m: 256.0"),
            encoding="utf-8",
        )
        with pytest.raises(WorldConfigError, match="beyond"):
            load_world(tmp_path / "w.yaml", _factories(), None)


class TestGoldenEarth:
    @pytest.fixture(scope="class")
    def world(self):
        return load_world(ASSETS / "earth_fixture.yaml", _factories(), None)

    def test_capabilities_follow_yaml(self, world):
        assert world.source.capabilities == frozenset(Capability)

    def test_golden_partitions_have_pois(self, world):
        ctx = build_context(world, CellKey.parse("s2_l13_u6606_v7009"))
        assert len(ctx.pois) > 50

    @pytest.mark.parametrize("key", GOLDEN_PARTITIONS)
    def test_context_gate(self, world, key):
        ctx = build_context(world, CellKey.parse(key))
        ctx.roads.validate()
        ctx.pois.validate()
        assert ctx.roads.n_nodes > 500
        labels = ctx.roads.walkable_components()
        _, sizes = np.unique(labels[labels >= 0], return_counts=True)
        # Rivers without in-tile bridges split the old town; still one
        # component must dominate.
        assert sizes.max() / sizes.sum() > 0.5
        for index in range(len(ctx.pois)):
            rule = DEFAULT_ACCESS_POLICY.classify("poi", ctx.pois.tags[index])
            if rule is not None and rule.category in (
                "healthcare",
                "education",
            ):
                assert ctx.access.blocked(ctx.pois.en[index][None])[0]
        stats = context_stats(ctx)
        assert 0.0 <= stats["blocked_frac"] < 0.7
        assert 0.0 < stats["urbanity_mean"] <= 1.0

    def test_cbd_is_more_urban_than_suburb(self, world):
        cbd = context_stats(
            build_context(world, CellKey.parse("s2_l13_u6606_v7009"))
        )
        suburb = context_stats(
            build_context(world, CellKey.parse("s2_l13_u6561_v6978"))
        )
        assert cbd["urbanity_mean"] > suburb["urbanity_mean"] + 0.2

    def test_inputs_hash_is_stable(self, world):
        partition = CellKey.parse(GOLDEN_PARTITIONS[0])
        assert (
            build_context(world, partition).inputs_hash
            == build_context(world, partition).inputs_hash
        )

    def test_render(self, world):
        image = render_context(
            build_context(world, CellKey.parse(GOLDEN_PARTITIONS[3]))
        )
        assert image.mode == "RGB" and image.width > image.height

import json
from pathlib import Path

import numpy as np
import pytest
import yaml
from engine.location.local_frame import EARTH_RADIUS_M
from engine.location.osm_source import (
    FixtureTileStore,
    register_osm_sources,
    tile_key,
)
from engine.location.placement import footprints_overlap
from engine.location.region_cache import features_from_json
from engine.pcg.bake import bake_partition, site_archetype, verify_recompute
from engine.pcg.domains.planet import PlanetDomain
from engine.pcg.graphs import load_site_specs, parse_site_specs
from engine.pcg.grid import CellKey
from engine.pcg.manifest import RecomputeStatus
from engine.pcg.overrides import format_site_key
from engine.pcg.sink import MemorySink
from engine.pcg.world import WorldFactories, parse_world
from engine.scene.planet import Planet
from engine.scene.planet_sink import (
    PlanetSink,
    encode_registered,
    read_manifest,
    tile_of,
)
from engine.utils.serialization import Serialization

from pcg import (
    EARTH_WORLD,
    PAYLOAD_VERSION,
    SERVICE_NPC_ARCHETYPE,
    SITES,
    ContentError,
    actor_key,
    check_content,
    load_sites,
    load_world_config,
)

_FIXTURES = (
    Path(__file__).resolve().parents[3]
    / "frontend/python/engine/location/tests/assets/pcg"
)
LUJIAZUI = CellKey.parse("s2_l13_u6606_v7009")
# Owns both real and synthetic sites; LUJIAZUI's only real shop loses its
# footprint conflict to a synthetic cubit_center.
MIXED_SITES = CellKey.parse("s2_l13_u6604_v7009")


def _fixture_world():
    """The robot earth world over the golden fixture tiles."""
    data = yaml.safe_load(EARTH_WORLD.read_text(encoding="utf-8"))
    data["source"] = {
        "type": "osm_fixture",
        "path": "earth_tiles",
        "capabilities": data["source"]["capabilities"],
    }
    return parse_world(data, _FIXTURES, register_osm_sources(WorldFactories()))


def _tile_features(partition: CellKey):
    store = FixtureTileStore(_FIXTURES / "earth_tiles")
    return features_from_json(store._read(tile_key(partition)))


@pytest.fixture(scope="module")
def content():
    return load_sites(_fixture_world())


def _bake(content, partition):
    sink = MemorySink()
    bake = bake_partition(
        content.runner,
        partition,
        sink,
        content.realizers,
        baked_at="t",
        validate=True,
    )
    return bake, sink


@pytest.fixture(scope="module")
def baked(content):
    return _bake(content, LUJIAZUI)


@pytest.fixture(scope="module")
def baked_mixed(content):
    return _bake(content, MIXED_SITES)


def _by_archetype(meshes, archetype):
    return [m for m in meshes if m.archetype == archetype]


class TestContent:
    def test_world_matches_the_server_planet(self):
        world = load_world_config(EARTH_WORLD, database_url="postgres://x")
        world.check_engine_domain(PlanetDomain(EARTH_RADIUS_M, 17))
        assert world.partition_lod == 13
        assert world.source.source_id.startswith("osm")

    def test_sites_yaml_is_complete(self):
        check_content(load_site_specs(SITES))

    def test_missing_assets_are_reported(self):
        data = yaml.safe_load(SITES.read_text(encoding="utf-8"))
        data["sites"]["mart"]["footprint_label"] = "no_such_mesh"
        data["sites"]["mart"]["params"]["npc"] = "no_such_npc"
        del data["sites"]["cubit_center"]["params"]["service"]
        with pytest.raises(ContentError) as err:
            check_content(parse_site_specs(data))
        text = str(err.value)
        assert "no_such_mesh" in text and "no_such_npc" in text
        assert "cubit_center: params.service" in text


class TestServiceNpcRealizer:
    def test_every_owned_site_gets_one_npc(self, baked):
        bake, _ = baked
        owned = bake.sites.owned
        assert len(owned) > 0
        npcs = _by_archetype(bake.meshes, SERVICE_NPC_ARCHETYPE)
        keys = [m.payload["site_key"] for m in npcs]
        assert sorted(keys) == sorted(
            format_site_key(k) for k in owned.site_key
        )
        actors = {m.payload["actor_key"] for m in npcs}
        assert len(actors) == len(npcs)
        for mesh in npcs:
            assert mesh.payload["payload_version"] == PAYLOAD_VERSION
            key = int(mesh.payload["site_key"], 16)
            assert mesh.payload["actor_key"] == actor_key(key, "npc", 0)

    def test_structures_only_for_synthetic_sites(self, baked_mixed):
        bake, _ = baked_mixed
        owned = bake.sites.owned
        structures = [m for m in bake.meshes if m.archetype.startswith("site.")]
        synthetic = {
            format_site_key(k): owned.kind[i]
            for i, k in enumerate(owned.site_key)
            if owned.synthetic[i]
        }
        assert {m.payload["site_key"] for m in structures} == set(synthetic)
        for mesh in structures:
            kind = synthetic[mesh.payload["site_key"]]
            assert mesh.archetype == site_archetype(kind)
            assert mesh.payload["synthetic"] == 1
        assert owned.synthetic.any() and not owned.synthetic.all()

    def test_npc_stands_between_footprint_and_road(self, content, baked):
        bake, _ = baked
        owned = bake.sites.owned
        chart = content.runner.world.domain.chart(LUJIAZUI)
        site_en = dict(
            zip(
                (format_site_key(k) for k in owned.site_key),
                chart.to_local(owned.q),
                strict=True,
            )
        )
        radius = dict(
            zip(
                (format_site_key(k) for k in owned.site_key),
                owned.footprint_m,
                strict=True,
            )
        )
        for mesh in _by_archetype(bake.meshes, SERVICE_NPC_ARCHETYPE):
            key = mesh.payload["site_key"]
            en = chart.to_local(np.array([mesh.q]))[0]
            gap = np.linalg.norm(en - site_en[key]) - radius[key]
            assert 0.5 < gap < 1.0

    def test_payloads_round_trip(self, baked):
        bake, _ = baked
        for mesh in bake.meshes:
            data = encode_registered(mesh.archetype, mesh.payload)
            decoded = Serialization.deserialize(mesh.archetype, data)
            assert {
                k: getattr(decoded, k) for k in mesh.payload
            } == mesh.payload

    def test_recompute_is_valid(self, baked):
        bake, _ = baked
        fresh = load_sites(_fixture_world())
        status = verify_recompute(fresh.runner, bake.manifest)
        assert status == RecomputeStatus.VALID


class TestPlanetSink:
    @pytest.fixture(scope="class")
    def committed(self, content, tmp_path_factory):
        root = tmp_path_factory.mktemp("planet")
        planet = Planet(EARTH_RADIUS_M, 17, 8, str(root))
        domain = content.runner.world.domain
        marker = root / "pcg_manifests" / "tile.json"
        sink = PlanetSink(
            planet, domain, _tile_features(LUJIAZUI), manifest_path=marker
        )
        bake = bake_partition(
            content.runner, LUJIAZUI, sink, content.realizers, baked_at="t"
        )
        return planet, sink, bake, marker

    def test_manifest_is_the_marker(self, committed):
        _, sink, bake, marker = committed
        assert sink.tiles
        assert read_manifest(marker) == bake.manifest
        assert json.loads(marker.read_text())["partition"] == str(LUJIAZUI)

    def test_dressing_keeps_clear_of_reservations(self, committed):
        planet, sink, bake, _ = committed
        reserved = sink.footprints(LUJIAZUI)
        assert len(reserved) == len(bake.reservations) > 0
        region = planet.region_cache[tile_of(LUJIAZUI)]
        placed = region.footprint_index.footprints
        for got, want in zip(placed, reserved, strict=False):
            assert (got.label, got.radius) == (want.label, want.radius)
            assert np.allclose(got.center, want.center)
        for footprint in placed[len(reserved) :]:
            for r in reserved:
                assert not footprints_overlap(footprint, r), footprint.label

    def test_frames_agree(self, content, committed):
        _, sink, bake, _ = committed
        chart = content.runner.world.domain.chart(LUJIAZUI)
        placed = sink.placed_meshes(LUJIAZUI)
        q = np.array([m.q for m in bake.meshes])
        chart_en = chart.to_local(q)
        tile_en = np.array([m.center for m in placed])
        assert np.abs(chart_en).max() > 100.0
        # Same sphere, same tangent point (up to canonical quantization).
        assert np.abs(chart_en - tile_en).max() < 0.01
        yaw = np.array([m.yaw for m in placed])
        chart_yaw = np.array([m.yaw_rad for m in bake.meshes])
        turn = np.angle(np.exp(1j * (yaw - chart_yaw)))
        assert np.abs(turn).max() < 1e-6

    def test_features_and_sites_share_the_tile_frame(self, content, committed):
        planet, _, _, _ = committed
        domain = content.runner.world.domain
        frame = planet.local_frame(tile_of(LUJIAZUI))
        q = LUJIAZUI.corners_q()
        via_chart = domain.chart(LUJIAZUI).to_local(q)
        via_frame = frame.to_local(domain.canonical_to_latlon(q))
        assert np.abs(via_frame - via_chart).max() < 0.01

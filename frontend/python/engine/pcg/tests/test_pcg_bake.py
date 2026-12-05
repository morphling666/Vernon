import dataclasses

import numpy as np
import pytest
from engine.pcg.bake import (
    BakeError,
    FootprintRealizer,
    Realization,
    bake_partition,
    realize_sites,
    site_archetype,
    verify_recompute,
)
from engine.pcg.feature import Feature, GeomType
from engine.pcg.graphs import SitesRunner, parse_site_specs
from engine.pcg.grid import CellKey
from engine.pcg.manifest import BakeManifest, RecomputeStatus
from engine.pcg.overrides import format_site_key
from engine.pcg.sink import MemorySink, Reservation
from engine.pcg.testing import (
    TOWN_CENTER,
    TOWN_DOMAIN,
    TOWN_SPEC,
    synthetic_town,
    town_block,
    town_spec,
    town_world,
)

CENTER = TOWN_CENTER
# A partition with a halo site (a neighbor's site within footprint reach).
HALO = CellKey(0, CENTER.lod, 5, 3)


@pytest.fixture(scope="module")
def runner():
    return SitesRunner(town_world(), town_spec())


@pytest.fixture(scope="module")
def baked(runner):
    out = {}
    for partition in sorted({*town_block(CENTER), *town_block(HALO)}):
        sink = MemorySink()
        bake = bake_partition(
            runner, partition, sink, baked_at="t", validate=True
        )
        out[partition] = (bake, sink)
    return out


def _reservation_rows(reservations) -> set[tuple]:
    return {(r.label, r.q, round(r.radius_m, 6)) for r in reservations}


class TestFootprintRealizer:
    def test_meshes_carry_site_identity(self, baked):
        bake, _ = baked[CENTER]
        owned = bake.sites.owned
        assert len(bake.meshes) == len(owned) > 0
        by_key = {m.payload["site_key"]: m for m in bake.meshes}
        for i in range(len(owned)):
            mesh = by_key[format_site_key(owned.site_key[i])]
            assert mesh.archetype == site_archetype(owned.kind[i])
            assert mesh.label == owned.kind[i]
            assert mesh.q == tuple(int(x) for x in owned.q[i])
            assert mesh.payload["synthetic"] == bool(owned.synthetic[i])
        assert any(abs(m.yaw_rad) > 1e-6 for m in bake.meshes)

    def test_synthetic_only_skips_poi_structures(self, runner, baked):
        bake, _ = baked[CENTER]
        spec = runner.spec
        realized = realize_sites(
            bake.sites,
            spec,
            TOWN_DOMAIN.chart(CENTER),
            {"footprint": FootprintRealizer(synthetic_only=True)},
        )
        owned = bake.sites.owned
        assert not owned.synthetic.all(), "fixture needs a POI-backed site"
        assert len(realized.meshes) == int(owned.synthetic.sum())
        assert all(m.payload["synthetic"] for m in realized.meshes)
        synthetic = bake.sites.sites.take(bake.sites.sites.synthetic)
        assert {r.q for r in realized.reservations} == {
            tuple(int(x) for x in q) for q in synthetic.q
        }


class TestBakePartition:
    def test_reservations_cover_owned_and_halo(self, baked):
        bake, sink = baked[HALO]
        sites = bake.sites.sites
        assert (~sites.owned).any(), "fixture needs halo sites"
        assert len(bake.reservations) == len(sites)
        assert {r.q for r in bake.reservations} == {
            tuple(int(x) for x in q) for q in sites.q
        }
        assert sink.reservations == list(bake.reservations)
        assert sink.meshes == list(bake.meshes)

    def test_halo_reservations_match_owner_bake(self, baked):
        bake, _ = baked[HALO]
        owners = {
            p: _reservation_rows(b.reservations) for p, (b, _) in baked.items()
        }
        for i in np.flatnonzero(~bake.sites.sites.owned):
            q = bake.sites.sites.q[i]
            owner = next(
                p for p in baked if p != HALO and p.contains(q[None])[0]
            )
            row = next(
                r
                for r in _reservation_rows(bake.reservations)
                if r[1] == tuple(int(x) for x in q)
            )
            assert row in owners[owner]

    def test_each_site_is_emitted_once_across_the_block(self, baked):
        keys = [
            m.payload["site_key"] for b, _ in baked.values() for m in b.meshes
        ]
        assert len(keys) == len(set(keys))

    def test_manifest_round_trips_and_is_committed(self, runner, baked):
        bake, sink = baked[CENTER]
        manifest = bake.manifest
        assert sink.manifests[CENTER] == manifest
        assert bake.committed == (CENTER,)
        assert BakeManifest.from_json(manifest.to_json()) == manifest
        assert manifest.world_id == runner.world.world_id
        assert manifest.domain_id == TOWN_DOMAIN.domain_id
        record = manifest.graphs["sites"]
        assert record.hash == bake.sites.graph_hash
        assert record.outputs_hash == bake.sites.outputs_hash()

    def test_recompute_is_valid(self, runner, baked):
        bake, _ = baked[CENTER]
        fresh = SitesRunner(town_world(), town_spec())
        assert verify_recompute(fresh, bake.manifest) == RecomputeStatus.VALID
        assert verify_recompute(runner, bake.manifest) == RecomputeStatus.VALID

    def test_recompute_detects_stale_inputs(self, baked):
        bake, _ = baked[CENTER]
        shop = Feature(
            "late_shop",
            "poi",
            GeomType.POINT,
            TOWN_DOMAIN.to_canonical(np.array([[2000.0, 2000.0]])),
            {"shop": "convenience"},
        )
        world = town_world([*synthetic_town(), shop])
        status = verify_recompute(
            SitesRunner(world, town_spec()), bake.manifest
        )
        assert status == RecomputeStatus.STALE_INPUTS

    def test_recompute_detects_stale_graph(self, baked):
        bake, _ = baked[CENTER]
        data = {**TOWN_SPEC, "max_move_m": 50}
        runner = SitesRunner(town_world(), parse_site_specs(data))
        status = verify_recompute(runner, bake.manifest)
        assert status == RecomputeStatus.STALE_GRAPH

    def test_recompute_rejects_other_world(self, baked):
        bake, _ = baked[CENTER]
        other = dataclasses.replace(bake.manifest, world_id="elsewhere")
        with pytest.raises(BakeError, match="elsewhere"):
            verify_recompute(SitesRunner(town_world(), town_spec()), other)

    def test_unknown_realizer_fails_before_baking(self, runner):
        sink = MemorySink()
        with pytest.raises(BakeError, match="cubit_center: 'footprint'"):
            bake_partition(runner, CENTER, sink, {"other": FootprintRealizer()})
        assert sink.meshes == [] and sink.manifests == {}

    def test_custom_realizer_receives_one_kind(self, runner):
        seen = []

        class Recorder:
            def realize(self, sites, spec, chart):
                assert set(sites.kind) <= {spec.kind}
                seen.append((spec.kind, len(sites), bool(sites.owned.all())))
                return Realization()

        sink = MemorySink()
        bake_partition(runner, CENTER, sink, {"footprint": Recorder()})
        kinds = [k for k, _, _ in seen]
        assert kinds == ["cubit_center", "cubit_center", "mart", "mart"]
        assert sink.meshes == [] and CENTER in sink.manifests


def test_reservation_rejects_empty_radius():
    with pytest.raises(ValueError, match="radius"):
        Reservation("x", (0, 0, 0), 0.0)

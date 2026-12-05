import dataclasses
import multiprocessing
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import pytest
from engine.pcg.feature import Capability
from engine.pcg.geometry import (
    RingSet,
    points_in_any_ring,
    points_in_ring,
    points_ring_distance,
    rasterize_rings,
)
from engine.pcg.graph import Fallback
from engine.pcg.graphs import (
    CellsMemo,
    SitesRunner,
    parse_site_specs,
    reach_m,
)
from engine.pcg.graphs.sites import OVERRIDE_REMOVE, concat_tables
from engine.pcg.graphs.sites_spec import SiteSpecError
from engine.pcg.grid import CellKey, cells_of
from engine.pcg.overrides import (
    OverrideError,
    SiteOverrides,
    format_site_key,
    load_overrides,
    parse_aliases,
    parse_overrides,
    parse_site_key,
)
from engine.pcg.sources.basic import EmptySource
from engine.pcg.testing import (
    TOWN_CENTER,
    TOWN_DOMAIN,
    TOWN_PARTITION_LOD,
    TOWN_SPEC,
    bake_hashes,
    synthetic_town,
    town_block,
    town_spec,
    town_world,
)
from engine.pcg.tools.site_tools import explain
from engine.pcg.world import World

CENTER = TOWN_CENTER


@pytest.fixture(scope="module")
def block():
    runner = SitesRunner(town_world(), town_spec())
    results = {p: runner.run(p) for p in town_block(CENTER)}
    return runner, results


def _with(runner: SitesRunner, overrides: SiteOverrides) -> SitesRunner:
    """Same world and caches, different overrides."""
    return SitesRunner(
        runner.world,
        runner.spec,
        overrides,
        contexts=runner.contexts,
        memo=runner.memo,
    )


def _spec(**changes):
    site = {**TOWN_SPEC["sites"]["mart"], **changes}
    return {"sites": {"mart": site}}


# --- spec / overrides parsing ------------------------------------------------


class TestSpec:
    def test_parses_town_spec(self):
        spec = town_spec()
        assert [s.kind for s in spec.sites] == ["cubit_center", "mart"]
        assert spec.max_move_m == 100.0
        mart = spec.by_kind("mart")
        assert mart.density.max_spacing_m == 200.0
        assert mart.synthetic.samples_per_side == 4
        assert mart.poi_rules[0].query.matches({"shop": "convenience"})

    @pytest.mark.parametrize(
        "changes",
        [
            {"scorers": {"nearby_beer": 1.0}},
            {"candidates": []},
            {"candidates": [{"synthetic": {"samples_per_side": 3}}]},
            {"candidates": [{"poi": {"shop": "*"}, "synthetic": {}}]},
            {"footprint_radius_m": 80},
            {"refill_depth": 0},
            {"colour": "red"},
            {
                "density": {
                    "levels": [
                        {"cell_m": 256, "min_spacing_m": 120},
                        {"cell_m": 512, "min_spacing_m": 200},
                    ]
                }
            },
        ],
    )
    def test_rejects_bad_specs(self, changes):
        with pytest.raises(SiteSpecError):
            parse_site_specs(_spec(**changes))

    def test_rejects_missing_keys_and_duplicates(self):
        site = dict(TOWN_SPEC["sites"]["mart"])
        del site["density"]
        with pytest.raises(SiteSpecError, match="density"):
            parse_site_specs({"sites": {"mart": site}})
        with pytest.raises(SiteSpecError):
            parse_site_specs({"sites": {}})
        with pytest.raises(SiteSpecError):
            parse_site_specs({**_spec(), "max_move_m": -1})

    def test_reach_formula(self):
        spec = parse_site_specs(_spec())
        mart = spec.sites[0]
        diag = 100.0
        expected = (
            2 * mart.density.max_spacing_m
            + diag
            + 2 * mart.anchor_offset_m
            + mart.footprint_radius_m
            + spec.max_move_m
            + mart.anchor_offset_m
        )
        assert reach_m(spec, {"mart": diag}) == pytest.approx(expected)
        # A later kind inherits the reach of earlier ones.
        town = town_spec()
        diags = {"cubit_center": 1448.0, "mart": 724.0}
        alone = reach_m(parse_site_specs(_spec()), {"mart": 724.0})
        assert reach_m(town, diags) > alone


class TestOverrideParsing:
    def test_site_keys(self):
        assert parse_site_key("0x00000000000000ff") == 255
        assert parse_site_key(7) == 7
        assert format_site_key(255) == "0x00000000000000ff"
        for bad in ("ff", True, -1, 1 << 64, "0x" + "f" * 17):
            with pytest.raises(OverrideError):
                parse_site_key(bad)

    def test_entries(self):
        parsed = parse_overrides(
            [
                {"site_key": "0x1", "action": "remove", "reason": "spam"},
                {
                    "site_key": "0x2",
                    "action": "move",
                    "at": {"x": 10.0, "y": 20.0},
                    "reason": "door",
                },
                {"cell": "s0_l5_u1_v2", "action": "forbid", "reason": "park"},
            ],
            TOWN_DOMAIN,
        )
        assert parsed["remove"] == {1}
        q = TOWN_DOMAIN.to_canonical(np.array([[10.0, 20.0]]))[0]
        assert parsed["move"] == {2: tuple(int(x) for x in q)}
        assert parsed["forbid"] == (CellKey(0, 5, 1, 2),)

    @pytest.mark.parametrize(
        "entries",
        [
            {"site_key": "0x1"},
            [{"site_key": "0x1", "action": "remove"}],
            [{"site_key": "0x1", "action": "nuke", "reason": "x"}],
            [{"site_key": "0x1", "action": "remove", "reason": "x", "a": 1}],
            [{"site_key": "0x1", "action": "move", "reason": "x"}],
            [
                {"site_key": "0x1", "action": "remove", "reason": "x"},
                {"site_key": "0x1", "action": "remove", "reason": "y"},
            ],
            [
                {
                    "site_key": "0x1",
                    "action": "move",
                    "at": {"lat": 1.0, "lon": 2.0},
                    "reason": "x",
                }
            ],
        ],
    )
    def test_rejects_bad_entries(self, entries):
        with pytest.raises((OverrideError, ValueError)):
            parse_overrides(entries, TOWN_DOMAIN)

    def test_aliases(self):
        assert parse_aliases({"0x2": "0x1"}) == {2: 1}
        with pytest.raises(OverrideError, match="more than one"):
            parse_aliases({"0x2": "0x1", "0x3": "0x1"})
        with pytest.raises(OverrideError, match="chains"):
            parse_aliases({"0x3": "0x2", "0x2": "0x1"})

    def test_hashes_follow_content_not_formatting(self, tmp_path):
        a, b = tmp_path / "a.yaml", tmp_path / "b.yaml"
        a.write_text(
            "- {site_key: '0x1', action: remove, reason: spam}\n",
            encoding="utf-8",
        )
        b.write_text(
            "- site_key: '0x1'\n  action: remove\n  reason: other words\n",
            encoding="utf-8",
        )
        ha = load_overrides(a, None, TOWN_DOMAIN).input_hashes()
        hb = load_overrides(b, None, TOWN_DOMAIN).input_hashes()
        assert ha == hb
        assert ha != SiteOverrides().input_hashes()
        with pytest.raises(OverrideError, match="both"):
            SiteOverrides(remove=frozenset({1}), move={1: (0, 0, 0)})


# --- geometry ----------------------------------------------------------------


def _brute_first(points, rings):
    out = np.full(len(points), -1)
    for k in reversed(range(len(rings))):
        out[points_in_ring(points, rings[k])] = k
    return out


class TestRingGeometry:
    def _rings(self, rng):
        rings = []
        for _ in range(40):
            n = int(rng.integers(3, 12))
            angle = np.sort(rng.uniform(0, 2 * np.pi, n))
            radius = rng.uniform(1, 25, n)
            center = rng.uniform(-60, 60, 2)
            ring = center + np.column_stack(
                [radius * np.cos(angle), radius * np.sin(angle)]
            )
            rings.append(np.round(ring, int(rng.integers(0, 3))))
        # A city-scale ring with thousands of edges, and a hole-like
        # concave star, exercise the size classes and edge buckets.
        t = np.linspace(0, 2 * np.pi, 3001)
        rings.append(np.column_stack([90 * np.cos(t), 70 * np.sin(t)]))
        star_t = np.linspace(0, 2 * np.pi, 41)[:-1]
        star_r = np.where(np.arange(40) % 2 == 0, 50.0, 15.0)
        rings.append(
            np.column_stack([star_r * np.cos(star_t), star_r * np.sin(star_t)])
        )
        rings.append(np.zeros((2, 2)))  # degenerate: contains nothing
        return rings

    def test_ring_set_matches_brute_force(self):
        rng = np.random.default_rng(11)
        for _ in range(5):
            rings = self._rings(rng)
            points = np.concatenate(
                [
                    rng.uniform(-100, 100, (3000, 2)),
                    np.round(rng.uniform(-100, 100, (500, 2))),
                    np.concatenate(rings[:-1])[:200],
                ]
            )
            ring_set = RingSet(rings)
            assert len(ring_set) == len(rings)
            expected = _brute_first(points, rings)
            assert np.array_equal(ring_set.first(points), expected)
            assert np.array_equal(points_in_any_ring(points, rings), expected)

    def test_raster_matches_center_sampling(self):
        rng = np.random.default_rng(12)
        for step in (0.75, 1.0, 2.5):
            rings = self._rings(rng)
            origin = np.array([-100.0, -100.0]) + rng.uniform(0, 1, 2)
            shape = (int(200 / step), int(180 / step))
            grid = rasterize_rings(rings, origin, step, shape)
            xs = origin[0] + (np.arange(shape[0]) + 0.5) * step
            ys = origin[1] + (np.arange(shape[1]) + 0.5) * step
            centers = np.stack(np.meshgrid(xs, ys, indexing="ij"), -1)
            hit = _brute_first(centers.reshape(-1, 2), rings) >= 0
            assert np.array_equal(grid, hit.reshape(shape))

    def test_empty_inputs(self):
        assert points_in_any_ring(np.zeros((3, 2)), []).tolist() == [-1] * 3
        assert not rasterize_rings([], np.zeros(2), 1.0, (4, 4)).any()
        assert RingSet([np.ones((5, 2))]).first(np.ones((1, 2)))[0] == -1


# --- sites on the synthetic town ---------------------------------------------


def _owned_union(results):
    return concat_tables(r.owned for r in results.values())


class TestSites:
    def test_each_partition_validates(self, block):
        runner, results = block
        for result in results.values():
            runner.validate(result)
            assert result.fallbacks == frozenset()
            assert result.partition in result.owners
            for owner in result.owners:
                for cells in runner.owner_cells(owner):
                    cells.validate(runner.spec.by_kind(cells.kind).refill_depth)

    def test_union_keeps_thresholds_and_identity(self, block):
        _, results = block
        sites = _owned_union(results)
        kinds = set(sites.kind)
        assert kinds == {"cubit_center", "mart"}
        assert np.unique(sites.site_key).size == len(sites)
        i, j = np.triu_indices(len(sites), 1)
        d = TOWN_DOMAIN.pair_distance(sites.q[i], sites.q[j])
        kind = np.array(sites.kind, dtype=object)
        same = kind[i] == kind[j]
        threshold = np.minimum(sites.spacing_m[i], sites.spacing_m[j])
        assert np.all(d[same] >= threshold[same])
        footprints = sites.footprint_m[i] + sites.footprint_m[j]
        assert np.all(d[~same] >= footprints[~same])

    def test_real_pois_are_preferred(self, block):
        _, results = block
        sites = _owned_union(results)
        real = [s for s in sites.source_id if s]
        assert real, "no POI-backed site in the town"
        assert all(s.startswith(("shop", "pharm")) for s in real)
        assert np.array_equal(
            sites.synthetic, np.array([not s for s in sites.source_id])
        )

    def test_building_clearance_applies_to_synthetic_only(self, block):
        runner, results = block
        sites = _owned_union(results)
        chart = TOWN_DOMAIN.chart(CENTER)
        en = chart.to_local(sites.q)
        gap = np.full(len(sites), np.inf)
        for feature in runner.world.source.items:
            if feature.kind == "building":
                ring = chart.to_local(feature.q)
                d = np.where(
                    points_in_ring(en, ring),
                    0.0,
                    points_ring_distance(en, ring),
                )
                np.minimum(gap, d, out=gap)
        clearance = np.array(
            [
                runner.spec.by_kind(k).footprint_radius_m
                + runner.spec.by_kind(k).clearance_m
                for k in sites.kind
            ]
        )
        # Allow quantization and the rim-sampled building test.
        assert np.all(gap[sites.synthetic] >= clearance[sites.synthetic] - 0.5)
        assert np.any(gap[~sites.synthetic] < clearance[~sites.synthetic])

    def test_halo_equals_neighbors_owned(self, block):
        _, results = block
        center = results[CENTER]
        border = TOWN_DOMAIN.chart(CENTER).cell_polygon(CENTER)
        chart = TOWN_DOMAIN.chart(CENTER)
        expected = []
        for p, result in results.items():
            if p == CENTER:
                continue
            owned = result.owned
            near = points_ring_distance(chart.to_local(owned.q), border)
            expected += [
                row[:-1]
                for row in owned.take(near <= owned.footprint_m).digest_rows()
            ]
        actual = [row[:-1] for row in center.halo.digest_rows()]
        assert actual == sorted(expected)
        assert all(not row[-1] for row in center.halo.digest_rows())

    def test_sites_keep_out_of_hospital(self, block):
        runner, results = block
        hospital = next(
            f for f in runner.world.source.items if f.source_id == "hospital"
        )
        sites = _owned_union(results)
        chart = TOWN_DOMAIN.chart(CENTER)
        ring = chart.to_local(hospital.q)
        en = chart.to_local(sites.q)
        inside = points_in_ring(en, ring)
        gap = points_ring_distance(en, ring)
        assert not inside.any()
        assert np.all(gap >= sites.footprint_m)

    def test_inter_kind_priority(self, block):
        _, results = block
        causes = [e.cause for r in results.values() for e in r.empty]
        assert not any(c.startswith("footprint_conflict:mart") for c in causes)
        for r in results.values():
            for e in r.empty:
                assert e.cell.parent(r.partition.lod) == r.partition

    def test_validate_catches_corruption(self, block):
        runner, results = block
        result = results[CENTER]
        twice = concat_tables([result.sites, result.sites.take([0])])
        with pytest.raises(ValueError, match="duplicate"):
            runner.validate(dataclasses.replace(result, sites=twice))

    def test_explain_traces_the_winner(self, block):
        runner, results = block
        site = results[CENTER].owned.take([0])
        report = explain(runner, site.from_q[0], radius_m=1.0)
        assert report["partition"] == str(CENTER)
        rows = [
            r
            for r in report["candidates"]
            if r["final"].startswith("site:") and r["kind"] == site.kind[0]
        ]
        assert rows
        assert rows[0]["site_key"] == format_site_key(site.site_key[0])
        assert rows[0]["distance_m"] == 0.0


class TestDeterminism:
    def test_warm_rerun_is_identical(self, block):
        runner, results = block
        hits = runner.memo.hits
        again = runner.run(CENTER)
        assert again.outputs_hash() == results[CENTER].outputs_hash()
        assert again.sites.digest_rows() == results[CENTER].sites.digest_rows()
        assert runner.memo.hits > hits

    def test_bake_order_and_disk_memo(self, block, tmp_path):
        _, results = block
        fresh = SitesRunner(
            town_world(), town_spec(), memo=CellsMemo(directory=tmp_path)
        )
        for p in reversed(sorted(results)):
            assert fresh.run(p).outputs_hash() == results[p].outputs_hash()
        reloaded = SitesRunner(
            town_world(), town_spec(), memo=CellsMemo(directory=tmp_path)
        )
        again = reloaded.run(CENTER)
        assert reloaded.memo.misses == 0
        assert again.outputs_hash() == results[CENTER].outputs_hash()

    def test_parallel_processes_agree(self, block):
        _, results = block
        names = [str(p) for p in sorted(results)]
        chunks = [names[::2], names[1::2]]
        ctx = multiprocessing.get_context("spawn")
        with ProcessPoolExecutor(2, mp_context=ctx) as pool:
            merged = {}
            for part in pool.map(bake_hashes, chunks):
                merged.update(part)
        assert merged == {str(p): r.outputs_hash() for p, r in results.items()}


class TestOverrides:
    def _site(self, block):
        _, results = block
        return results[CENTER].owned.take([0])

    def test_remove_keeps_memo(self, block):
        runner, results = block
        site = self._site(block)
        key = int(site.site_key[0])
        misses = runner.memo.misses
        removed = _with(runner, SiteOverrides(remove=frozenset({key})))
        result = removed.run(CENTER)
        assert runner.memo.misses == misses
        assert key not in result.sites.site_key.tolist()
        cell = CellKey(*(int(x) for x in site.cell[0]))
        assert any(
            e.cell == cell and e.cause == OVERRIDE_REMOVE for e in result.empty
        )
        assert len(result.owned) == len(results[CENTER].owned) - 1
        assert removed.graph_hash != runner.graph_hash

    def test_move(self, block):
        runner, _ = block
        site = self._site(block)
        key = int(site.site_key[0])
        chart = TOWN_DOMAIN.chart(CENTER)
        target = chart.quantize(chart.to_local(site.q) + [[12.0, 0.0]])[0]
        moved = _with(
            runner, SiteOverrides(move={key: tuple(int(x) for x in target)})
        )
        result = moved.run(CENTER)
        moved.validate(result)
        row = result.sites.take(result.sites.site_key == key)
        assert row.moved.tolist() == [True]
        assert row.q[0].tolist() == target.tolist()
        assert row.from_q[0].tolist() == site.q[0].tolist()

        far = chart.quantize(chart.to_local(site.q) + [[150.0, 0.0]])[0]
        too_far = _with(
            runner, SiteOverrides(move={key: tuple(int(x) for x in far)})
        )
        with pytest.raises(OverrideError, match="max_move_m"):
            too_far.run(CENTER)

    def test_forbid(self, block):
        runner, _ = block
        site = self._site(block)
        cell = cells_of(site.q, 9)[0]  # 8 m cell around the site
        forbid = _with(runner, SiteOverrides(forbid=(cell,)))
        result = forbid.run(CENTER)
        forbid.validate(result)
        assert not cell.contains(result.sites.q).any()

    def test_alias(self, block):
        runner, results = block
        site = self._site(block)
        key = int(site.site_key[0])
        aliased = _with(runner, SiteOverrides(aliases={key: 0x1234}))
        result = aliased.run(CENTER)
        keys = result.owned.site_key.tolist()
        assert 0x1234 in keys and key not in keys
        assert len(result.owned) == len(results[CENTER].owned)


class TestFallbacks:
    def test_empty_source(self):
        world = World(
            "empty", 3, True, TOWN_DOMAIN, TOWN_PARTITION_LOD, EmptySource()
        )
        runner = SitesRunner(world, town_spec())
        result = runner.run(CENTER)
        runner.validate(result)
        assert len(result.sites) == 0
        assert result.fallbacks == {
            Fallback.SYNTHETIC_ONLY,
            Fallback.ALL_WALKABLE,
        }
        assert result.empty
        assert {e.cause for e in result.empty} == {"below_min_urbanity"}

    def test_missing_pois_is_synthetic_only(self):
        features = synthetic_town(
            lo=1664.0, hi=2432.0, dense_lo=1856.0, dense_hi=2240.0
        )
        world = town_world(
            features, capabilities=set(Capability) - {Capability.POIS}
        )
        runner = SitesRunner(world, town_spec())
        result = runner.run(CENTER)
        runner.validate(result)
        assert result.fallbacks == {Fallback.SYNTHETIC_ONLY}
        assert len(result.owned)
        assert result.owned.synthetic.all()
        assert not any(result.owned.source_id)

    def test_wrong_lod_is_rejected(self, block):
        runner, _ = block
        with pytest.raises(ValueError, match="partition_lod"):
            runner.run(CENTER.parent(2))

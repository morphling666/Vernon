import json
from pathlib import Path

import pytest
from engine.location.osm_source import register_osm_sources
from engine.location.scripts.pcg import main as pcg_main
from engine.pcg.graphs import SitesRunner, load_site_specs
from engine.pcg.grid import CellKey
from engine.pcg.tools.site_tools import explain, site_stats
from engine.pcg.world import WorldFactories, load_world

ASSETS = Path(__file__).resolve().parent / "assets" / "pcg"
SITES = ASSETS / "sites.yaml"
LUJIAZUI = CellKey.parse("s2_l13_u6606_v7009")
OLD_TOWN = CellKey.parse("s2_l13_u6605_v7008")
TOWN = CellKey.parse("s0_l2_u1_v1")


def _runner(world_file: str) -> SitesRunner:
    world = load_world(
        ASSETS / world_file, register_osm_sources(WorldFactories()), None
    )
    return SitesRunner(world, load_site_specs(SITES))


@pytest.fixture(scope="module")
def earth():
    runner = _runner("earth_fixture.yaml")
    return runner, site_stats(runner, [LUJIAZUI, OLD_TOWN])


@pytest.fixture(scope="module")
def town():
    return _runner("flat_town.yaml")


class TestEarthGolden:
    def test_stats_gate(self, earth):
        _, report = earth
        assert report["safety_violations"] == []
        assert report["min_spacing_ratio"] >= 1.0
        assert report["fallbacks"] == []
        for kind in ("cubit_center", "mart"):
            stats = report["kinds"][kind]
            assert stats["sites"] > 0
            assert stats["by_urbanity"].get("city", 0) > 0
        assert report["kinds"]["mart"]["real_poi_rate"] > 0.0
        # Generous bounds; the budgets are measured with `pcg stats`.
        assert report["timing_ms"]["warm_mean"] < 250.0

    def test_validate_and_fresh_rerun(self, earth):
        runner, _ = earth
        result = runner.run(LUJIAZUI)
        runner.validate(result)
        assert len(result.owned) > 0
        fresh = _runner("earth_fixture.yaml").run(LUJIAZUI)
        assert fresh.outputs_hash() == result.outputs_hash()
        assert fresh.sites.digest_rows() == result.sites.digest_rows()

    def test_shared_border_agrees(self, earth):
        runner, _ = earth
        a, b = runner.run(LUJIAZUI), runner.run(OLD_TOWN)
        for mine, other in ((a, b), (b, a)):
            halo = mine.halo
            shared = halo.take(other.partition.contains(halo.q))
            owned = {r[:-1] for r in other.owned.digest_rows()}
            assert {r[:-1] for r in shared.digest_rows()} <= owned

    def test_explain_reports_every_round(self, earth):
        runner, _ = earth
        site = runner.run(LUJIAZUI).owned.take([0])
        report = explain(runner, site.from_q[0], radius_m=60.0)
        finals = {row["final"] for row in report["candidates"]}
        assert any(f.startswith("site:") for f in finals)
        assert all(row["round1"] for row in report["candidates"])


class TestFlatTown:
    def test_same_spec_is_valid_on_flat_worlds(self, town):
        result = town.run(TOWN)
        town.validate(result)
        assert result.fallbacks == frozenset()
        assert len(result.owned) >= 1
        report = site_stats(town, [TOWN])
        assert report["safety_violations"] == []


class TestCli:
    def test_stats_explain_and_inspect(self, tmp_path, capsys):
        world = str(ASSETS / "flat_town.yaml")
        out = tmp_path / "stats.json"
        code = pcg_main(
            [
                "stats",
                "--world",
                world,
                "--sites",
                str(SITES),
                "--partition",
                str(TOWN),
                "--out",
                str(out),
            ]
        )
        assert code == 0
        report = json.loads(out.read_text(encoding="utf-8"))
        assert report["partitions"] == 1
        assert report["safety_violations"] == []

        capsys.readouterr()
        assert (
            pcg_main(
                [
                    "explain",
                    "--world",
                    world,
                    "--sites",
                    str(SITES),
                    "--near",
                    "768,768",
                    "--radius-m",
                    "300",
                ]
            )
            == 0
        )
        trace = json.loads(capsys.readouterr().out)
        assert trace["partition"] == str(TOWN)
        assert trace["candidates"]

        inspect = tmp_path / "inspect"
        code = pcg_main(
            [
                "inspect",
                "--world",
                world,
                "--partition",
                str(TOWN),
                "--sites",
                str(SITES),
                "--out",
                str(inspect),
                "--max-px",
                "400",
            ]
        )
        assert code == 0
        assert (inspect / f"{TOWN}.png").stat().st_size > 0
        stats = json.loads((inspect / f"{TOWN}.json").read_text("utf-8"))
        assert stats["sites"]["owned"] >= 1

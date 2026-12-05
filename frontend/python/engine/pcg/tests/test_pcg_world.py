import numpy as np
import pytest
from engine.pcg.domains.flat import FlatDomain
from engine.pcg.domains.planet import PlanetDomain
from engine.pcg.feature import Capability, Feature, GeomType
from engine.pcg.graph import GraphRegistry, GraphStage, pcg_graph
from engine.pcg.grid import CellKey
from engine.pcg.sources import EmptySource, LayeredSource, MemorySource
from engine.pcg.world import (
    WorldConfigError,
    WorldFactories,
    load_world,
    parse_world,
)

DOMAIN = FlatDomain(2048.0, 12)
CELL = CellKey(0, 3, 2, 2)


def _point(source_id: str, cell: CellKey, **tags) -> Feature:
    return Feature(source_id, "poi", GeomType.POINT, cell.center_q(), tags)


class TestFeature:
    def test_immutable_geometry_and_tags(self):
        feature = _point("osm:node/1", CELL, amenity="pharmacy")
        with pytest.raises(ValueError):
            feature.q[0, 1] = 0
        with pytest.raises(TypeError):
            feature.tags["shop"] = "x"

    def test_geometry_validation(self):
        line = np.array([[0, 0, 0], [0, 5, 5]])
        with pytest.raises(ValueError):
            Feature("a", "road", GeomType.POLYGON, line)
        with pytest.raises(ValueError):
            Feature("a", "road", "line", line, ring_offsets=np.array([0]))
        ring = np.array([[0, 0, 0], [0, 9, 0], [0, 9, 9]] * 2)
        multi = Feature(
            "a", "water", "multipolygon", ring, ring_offsets=np.array([0, 3])
        )
        assert [r.shape[0] for r in multi.rings()] == [3, 3]


class TestSources:
    def test_empty(self):
        source = EmptySource()
        assert source.features([CELL]) == []
        assert source.capabilities == frozenset()

    def test_memory_source_filters_and_sorts(self):
        far = CellKey(0, 3, 6, 6)
        source = MemorySource.of(
            [_point("b", CELL), _point("a", CELL), _point("c", far)]
        )
        assert [f.source_id for f in source.features([CELL])] == ["a", "b"]
        assert source.inputs_hash([CELL]) != source.inputs_hash([far])
        assert source.inputs_hash([CELL]) == MemorySource.of(
            [_point("a", CELL), _point("b", CELL)]
        ).inputs_hash([CELL])
        with pytest.raises(ValueError):
            MemorySource.of([_point("a", CELL), _point("a", far)])

    def test_layered_first_wins(self):
        overlay = MemorySource.of(
            [_point("a", CELL, shop="mart")],
            source_id="overlay",
            capabilities=[Capability.POIS],
        )
        base = MemorySource.of(
            [_point("a", CELL, shop="old"), _point("b", CELL)],
            source_id="base",
            capabilities=[Capability.WALKABILITY],
        )
        layered = LayeredSource((overlay, base))
        features = layered.features([CELL])
        assert [f.source_id for f in features] == ["a", "b"]
        assert features[0].tags["shop"] == "mart"
        assert layered.capabilities == {Capability.POIS, Capability.WALKABILITY}
        swapped = LayeredSource((base, overlay))
        assert swapped.inputs_hash([CELL]) != layered.inputs_hash([CELL])


def _registry() -> GraphRegistry:
    registry = GraphRegistry()
    pcg_graph("sites", 1, GraphStage.STRUCTURE, registry=registry)(
        lambda ctx, spec: None
    )
    return registry


ARENA = {
    "world_id": "arena_01",
    "seed": 7,
    "real_world": False,
    "domain": {"type": "flat", "length_m": 2048, "lod_num": 12},
    "partition_lod": 3,
    "source": {"type": "empty"},
    "graphs": ["sites"],
    "overrides": "overrides/arena_01.yaml",
}


class TestWorld:
    def test_parse(self, tmp_path):
        world = parse_world(ARENA, tmp_path, registry=_registry())
        assert world.domain == DOMAIN
        assert world.graphs == ("sites",)
        assert (
            world.overrides == (tmp_path / "overrides/arena_01.yaml").resolve()
        )
        assert world.aliases is None
        world.check_engine_domain(FlatDomain(2048.0, 12))
        with pytest.raises(WorldConfigError, match="does not match"):
            world.check_engine_domain(FlatDomain(1024.0, 12))

    def test_load_yaml_and_planet(self, tmp_path):
        path = tmp_path / "earth.yaml"
        path.write_text(
            "world_id: earth\nseed: 1\nreal_world: true\n"
            "domain: {type: planet, radius_m: 6371000, lod_num: 17}\n"
            "partition_lod: 13\nsource: {type: empty}\n",
            encoding="utf-8",
        )
        world = load_world(path, registry=None)
        assert world.domain == PlanetDomain(6_371_000.0, 17)
        assert world.real_world

    @pytest.mark.parametrize(
        ("change", "message"),
        [
            ({"colour": 1}, "unknown keys"),
            ({"seed": "7"}, "seed"),
            ({"real_world": "no"}, "real_world"),
            ({"domain": {"type": "torus"}}, "domain type"),
            ({"domain": {"type": "flat", "length_m": 1}}, "exactly"),
            ({"partition_lod": 12}, "partition_lod"),
            ({"source": {"type": "osm_postgres"}}, "source type"),
            ({"graphs": ["landmarks"]}, "unregistered"),
        ],
    )
    def test_strict_validation(self, tmp_path, change, message):
        with pytest.raises(WorldConfigError, match=message):
            parse_world({**ARENA, **change}, tmp_path, registry=_registry())

    def test_missing_keys(self, tmp_path):
        data = {k: v for k, v in ARENA.items() if k != "seed"}
        with pytest.raises(WorldConfigError, match="missing"):
            parse_world(data, tmp_path, registry=_registry())

    def test_source_factory_registration(self, tmp_path):
        factories = WorldFactories()
        seen = {}

        def make(params, ctx):
            seen.update(params=dict(params), world=ctx.world_id)
            return EmptySource(source_id="custom")

        factories.register_source("custom", make)
        with pytest.raises(ValueError):
            factories.register_source("custom", make)
        data = {**ARENA, "source": {"type": "custom", "path": "x.osm"}}
        world = parse_world(data, tmp_path, factories, _registry())
        assert world.source.source_id == "custom"
        assert seen == {"params": {"path": "x.osm"}, "world": "arena_01"}

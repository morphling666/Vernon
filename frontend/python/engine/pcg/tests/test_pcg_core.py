"""PointSet, graph registry/hashing, debug recorder, manifest and sink."""

import numpy as np
import pytest
from engine.pcg.debug import DebugRecorder
from engine.pcg.domains.flat import FlatDomain
from engine.pcg.feature import Capability
from engine.pcg.graph import (
    Fallback,
    GraphRegistry,
    GraphStage,
    MissingCapabilityError,
    pcg_graph,
)
from engine.pcg.grid import CellKey
from engine.pcg.manifest import BakeManifest, GraphRecord, RecomputeStatus
from engine.pcg.pointset import PointSet
from engine.pcg.sink import (
    MemorySink,
    MeshInstance,
    SpawnEntry,
    SpawnFieldInstance,
)

DOMAIN = FlatDomain(1024.0, 10)
PARTITION = CellKey(0, 2, 1, 1)


def _points(n: int) -> PointSet:
    q = np.column_stack(
        [np.zeros(n), np.arange(n) * 1000, np.arange(n) * 7]
    ).astype(np.int64)
    chart = DOMAIN.chart(PARTITION)
    return PointSet(
        q=q,
        en=chart.to_local(q),
        key=np.arange(n, dtype=np.uint64) + 100,
        attrs={"score": np.linspace(0.0, 1.0, n)},
    )


class TestPointSet:
    def test_take_concat_attrs(self):
        points = _points(5)
        points.validate(DOMAIN.chart(PARTITION))
        subset = points.take(np.array([4, 0]))
        assert subset.key.tolist() == [104, 100]
        both = PointSet.concat([subset, points.take(points.key > 102)])
        assert len(both) == 4
        assert both.attr("score").shape == (4,)
        tagged = points.with_attr("kind", np.full(5, 3, dtype=np.int8))
        assert "kind" not in points.attrs
        assert tagged.without_attr("kind").attrs.keys() == points.attrs.keys()

    def test_empty_and_sorted(self):
        empty = PointSet.empty({"score": np.float64})
        empty.validate()
        assert len(empty) == 0
        points = _points(4).take(np.array([3, 1, 2, 0]))
        assert points.sorted_by_key().key.tolist() == [100, 101, 102, 103]

    def test_validation_errors(self):
        points = _points(3)
        with pytest.raises(ValueError):
            points.with_attr("bad", np.zeros(2))
        with pytest.raises(ValueError):
            PointSet.concat([points, points.without_attr("score")])
        dup = PointSet(points.q, points.en, np.zeros(3, np.uint64))
        with pytest.raises(ValueError, match="unique"):
            dup.validate()
        drift = PointSet(points.q, points.en + 1.0, points.key)
        with pytest.raises(ValueError, match="drifts"):
            drift.validate(DOMAIN.chart(PARTITION))
        with pytest.raises(KeyError, match="missing"):
            points.attr("nope")

    def test_arrays_are_not_shared_mutably(self):
        points = _points(3)
        before = points.attr("score").copy()
        points.with_attr("score", np.zeros(3))
        assert np.array_equal(points.attr("score"), before)


class TestGraph:
    def _registry(self) -> GraphRegistry:
        registry = GraphRegistry()

        @pcg_graph(
            "sites",
            version=1,
            stage=GraphStage.STRUCTURE,
            requires={
                Capability.POIS: Fallback.SYNTHETIC_ONLY,
                Capability.WALKABILITY: None,
            },
            registry=registry,
        )
        def sites(ctx, spec):
            return spec

        return registry

    def test_registry(self):
        registry = self._registry()
        assert "sites" in registry and registry.ids() == ["sites"]
        assert registry.get("sites").fn(None, 3) == 3
        with pytest.raises(KeyError, match="unknown graph"):
            registry.get("landmarks")
        with pytest.raises(ValueError, match="already"):
            registry.register(registry.get("sites"))

    def test_fallbacks(self):
        graph = self._registry().get("sites")
        caps = {Capability.POIS, Capability.WALKABILITY}
        assert graph.active_fallbacks(caps) == frozenset()
        assert graph.active_fallbacks({Capability.WALKABILITY}) == {
            Fallback.SYNTHETIC_ONLY
        }
        with pytest.raises(MissingCapabilityError) as info:
            graph.active_fallbacks({Capability.POIS})
        assert info.value.missing == ["walkability"]

    def test_hash_is_stable_and_sensitive(self):
        graph = self._registry().get("sites")
        spec = {"levels": [{"cell_m": 600, "min_spacing_m": 300.0}]}
        h = graph.hash(spec, {"overrides": "aa"})
        assert h.startswith("v1:")
        assert h == graph.hash(
            {"levels": ({"min_spacing_m": 300.0, "cell_m": 600},)},
            {"overrides": "aa"},
        )
        assert h != graph.hash(spec, {"overrides": "ab"})
        assert h != graph.hash({"levels": []}, {"overrides": "aa"})
        with pytest.raises(ValueError):
            graph.hash({"x": float("nan")})
        with pytest.raises(TypeError):
            graph.hash({"x": object()})

    def test_bad_definitions(self):
        with pytest.raises(ValueError):
            pcg_graph("g", 0, GraphStage.SPAWN, registry=GraphRegistry())(
                lambda c, s: None
            )
        with pytest.raises(ValueError):
            pcg_graph(
                "g",
                1,
                GraphStage.SPAWN,
                partition="big",
                registry=GraphRegistry(),
            )(lambda c, s: None)


def test_debug_recorder():
    recorder = DebugRecorder(detailed=True)
    recorder.reject("access", "healthcare", np.array([5, 6], np.uint64))
    recorder.reject("access", "healthcare", np.array([], np.uint64))
    recorder.reject("top_k", "outranked", np.array([5], np.uint64))
    assert [r.stage for r in recorder.explain(5)] == ["access", "top_k"]
    assert recorder.summary() == {"access:healthcare": 2, "top_k:outranked": 1}
    cheap = DebugRecorder()
    cheap.reject("a", "b", np.array([1], np.uint64))
    assert cheap.rejections == [] and cheap.summary() == {"a:b": 1}


def _manifest(**changes) -> BakeManifest:
    base = dict(
        world_id="arena_01",
        world_seed=7,
        domain_id=DOMAIN.domain_id,
        partition=PARTITION,
        source_id="empty",
        inputs_hash="in",
        graphs={"sites": GraphRecord("v1:g", "out")},
        engine_build="abc",
        baked_at="2026-10-09T21:00:00+08:00",
    )
    base.update(changes)
    return BakeManifest(**base)


def test_manifest_json_round_trip_and_recompute():
    manifest = _manifest()
    assert BakeManifest.from_json(manifest.to_json()) == manifest
    check = manifest.check_recompute
    assert check("in", "sites", "v1:g", "out") == RecomputeStatus.VALID
    assert check("x", "sites", "v1:g", "out") == RecomputeStatus.STALE_INPUTS
    assert check("in", "sites", "v2:g", "out") == RecomputeStatus.STALE_GRAPH
    assert check("in", "other", "v1:g", "out") == RecomputeStatus.STALE_GRAPH
    assert check("in", "sites", "v1:g", "x") == RecomputeStatus.OUTPUT_MISMATCH
    with pytest.raises(ValueError, match="version"):
        BakeManifest.from_json('{"manifest_version": 99}')


def test_memory_sink_outputs_hash_is_order_independent():
    meshes = [
        MeshInstance(
            "cubit_center",
            (0, 10, 20),
            archetype="site.cubit_center",
            payload={"payload_version": 1, "site_key": "0x1"},
        ),
        MeshInstance("tree", (0, 30, 40), yaw_rad=0.5),
    ]
    spawn = SpawnFieldInstance(
        "monster",
        "forest",
        np.array([[0, 0, 0], [0, 9, 0], [0, 9, 9]]),
        radius_m=5.0,
        seed=3,
        density=0.1,
        entries=(SpawnEntry("slime", 1.0),),
    )
    a, b = MemorySink(), MemorySink()
    for mesh in meshes:
        a.add_mesh(mesh)
    for mesh in reversed(meshes):
        b.add_mesh(mesh)
    a.add_spawn_field(spawn)
    b.add_spawn_field(spawn)
    assert a.outputs_hash() == b.outputs_hash()
    b.add_mesh(MeshInstance("tree", (0, 30, 41)))
    assert a.outputs_hash() != b.outputs_hash()
    assert a.commit(PARTITION, _manifest()) == [PARTITION]
    with pytest.raises(ValueError):
        a.commit(CellKey(0, 2, 0, 0), _manifest())
    with pytest.raises(ValueError):
        SpawnFieldInstance("m", "f", np.zeros((2, 3), np.int64), 1.0, 0, 1.0)

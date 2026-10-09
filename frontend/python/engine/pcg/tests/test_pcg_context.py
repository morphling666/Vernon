import numpy as np
import pytest
from engine.pcg.context import (
    DEFAULT_ACCESS_POLICY,
    AccessMask,
    AccessPolicy,
    AccessRule,
    ContextCache,
    ContextConfig,
    FieldConfig,
    PoiIndex,
    RoadGraph,
    ScalarFields,
    build_context,
    project_features,
    road_flags,
)
from engine.pcg.domains.flat import FlatDomain
from engine.pcg.feature import Capability, Feature, GeomType
from engine.pcg.geometry import (
    SegmentSet,
    point_segment_distance,
    points_in_any_ring,
    points_in_ring,
    sample_polyline,
)
from engine.pcg.grid import CellKey
from engine.pcg.sources.basic import MemorySource, features_touching
from engine.pcg.tags import TagQuery, is_poi
from engine.pcg.world import World

DOMAIN = FlatDomain(2048.0, 12)
PARTITION = CellKey(0, 2, 1, 1)  # [512, 1024)^2, chart origin at (768, 768)
CHART = DOMAIN.chart(PARTITION)


def _feature(source_id, kind, geom, en, tags, offsets=None) -> Feature:
    return Feature(
        source_id=source_id,
        kind=kind,
        geom_type=geom,
        q=CHART.quantize(np.asarray(en, dtype=np.float64)),
        tags=tags,
        ring_offsets=None if offsets is None else np.asarray(offsets),
    )


def _square(cx, cy, half):
    return [
        (cx - half, cy - half),
        (cx + half, cy - half),
        (cx + half, cy + half),
        (cx - half, cy + half),
        (cx - half, cy - half),
    ]


def _line(source_id, en, **tags) -> Feature:
    return _feature(source_id, "road", GeomType.LINE, en, tags)


class TestTagQuery:
    def test_globs_and_any(self):
        query = TagQuery.of(
            {"highway": ["motorway", "*_link"], "healthcare": "*"}
        )
        assert query.matches({"highway": "trunk_link"})
        assert query.matches({"healthcare": "clinic"})
        assert not query.matches({"highway": "primary"})
        assert TagQuery.of(query.to_json()) == query

    def test_is_poi(self):
        assert is_poi({"amenity": "cafe"})
        assert not is_poi({"highway": "residential"})


class TestGeometry:
    def test_point_in_ring_open_and_closed(self):
        ring = np.array(_square(0.0, 0.0, 1.0))
        pts = np.array([[0.0, 0.0], [2.0, 0.0], [0.99, -0.99]])
        expected = [True, False, True]
        assert points_in_ring(pts, ring).tolist() == expected
        assert points_in_ring(pts, ring[:-1]).tolist() == expected

    def test_any_ring_first_owner_matches_brute_force(self):
        rng = np.random.default_rng(3)
        rings = [
            np.array(_square(*rng.uniform(-50, 50, 2), rng.uniform(2, 20)))
            for _ in range(30)
        ]
        pts = rng.uniform(-70, 70, (2000, 2))
        owner = points_in_any_ring(pts, rings)
        brute = np.full(len(pts), -1)
        for k in reversed(range(len(rings))):
            brute[points_in_ring(pts, rings[k])] = k
        assert np.array_equal(owner, brute)

    def test_segment_nearest_matches_brute_force_with_long_segments(self):
        rng = np.random.default_rng(5)
        a = rng.uniform(-300, 300, (40, 2))
        b = a + rng.uniform(-250, 250, (40, 2))
        segments = SegmentSet(a, b, piece_m=7.0)
        pts = rng.uniform(-400, 400, (3000, 2))
        dist, index = segments.nearest(pts, 20.0)
        brute = np.stack(
            [
                point_segment_distance(
                    pts, np.tile(s, (len(pts), 1)), np.tile(e, (len(pts), 1))
                )
                for s, e in zip(a, b, strict=True)
            ],
            axis=1,
        )
        best = brute.min(axis=1)
        within = best <= 20.0
        assert np.array_equal(np.isfinite(dist), within)
        assert np.allclose(dist[within], best[within])
        assert np.allclose(
            brute[np.flatnonzero(within), index[within]], best[within]
        )

    def test_sample_polyline_preserves_length(self):
        line = np.array([[0.0, 0.0], [10.0, 0.0], [10.0, 7.0]])
        points, weights = sample_polyline(line, 3.0)
        assert weights.sum() == pytest.approx(17.0)
        assert points.shape[0] == 4 + 3


class TestSources:
    def test_touch_filter_matches_bbox_overlap(self):
        inside = _line("a", [(-10, 0), (10, 0)], highway="residential")
        outside = _feature(
            "b", "poi", GeomType.POINT, [(-600, -600)], {"amenity": "cafe"}
        )
        kept = features_touching([inside, outside], [PARTITION])
        assert [f.source_id for f in kept] == ["a"]


class TestRoadGraph:
    def test_flags(self):
        assert road_flags({"highway": "motorway"}) == (False, True)
        assert road_flags({"highway": "footway"}) == (True, False)
        assert road_flags({"highway": "service", "access": "private"}) == (
            False,
            True,
        )
        assert road_flags(
            {"highway": "service", "access": "private", "foot": "yes"}
        ) == (True, True)
        assert road_flags(
            {"highway": "service", "access": "private"}, trust_access_tags=False
        ) == (True, True)
        assert road_flags({"highway": "construction"}) == (False, False)

    def _graph(self, *features, trust=True) -> RoadGraph:
        graph = RoadGraph.build(
            project_features(list(features), CHART),
            CHART,
            trust_access_tags=trust,
        )
        graph.validate()
        return graph

    def test_ways_crossing_at_interior_vertex_connect(self):
        street = _line(
            "s", [(-100, 0), (0, 0), (100, 0)], highway="residential"
        )
        foot = _line("f", [(0, -100), (0, 0), (0, 100)], highway="footway")
        graph = self._graph(street, foot)
        assert graph.n_nodes == 5
        labels = graph.walkable_components()
        assert len(set(labels.tolist())) == 1
        start, _ = graph.nearest_walkable_node(np.array([[-100.0, 0.0]]))
        dist = graph.walk_distances(start)
        end, _ = graph.nearest_walkable_node(np.array([[0.0, 100.0]]))
        assert dist[end[0]] == pytest.approx(200.0, abs=0.05)

    def test_parallel_ways_merge_and_or_flags(self):
        a = _line("a", [(0, 0), (50, 0)], highway="motorway")
        b = _line("b", [(50, 0), (0, 0)], highway="footway")
        graph = self._graph(a, b)
        assert graph.edges.shape[0] == 1
        assert graph.walkable.tolist() == [True]
        assert graph.drivable.tolist() == [True]

    def test_motorway_is_not_walkable(self):
        graph = self._graph(_line("m", [(0, 0), (80, 0)], highway="motorway"))
        assert graph.walkable.tolist() == [False]
        assert (graph.walkable_components() == -1).all()
        node, dist = graph.nearest_walkable_node(np.zeros((1, 2)))
        assert node[0] == -1 and np.isinf(dist[0])

    def test_empty(self):
        graph = self._graph()
        assert graph.n_nodes == 0
        assert graph.walk_distances(np.array([0])).shape == (0,)


class TestPoiIndex:
    def test_points_and_areas(self):
        cafe = _feature(
            "c", "poi", GeomType.POINT, [(5, 5)], {"amenity": "cafe"}
        )
        school = _feature(
            "s",
            "landuse",
            GeomType.POLYGON,
            _square(100, 0, 20),
            {"amenity": "school"},
        )
        road = _line("r", [(0, 0), (10, 0)], highway="residential")
        index = PoiIndex.build(
            project_features([cafe, school, road], CHART), CHART
        )
        index.validate()
        assert index.source_ids == ("c", "s")
        assert np.allclose(index.en[1], [100.0, 0.0], atol=0.05)
        assert index.area_m2[1] == pytest.approx(1600.0, rel=1e-3)
        assert index.select(TagQuery.of({"amenity": "school"})).tolist() == [1]
        assert index.within(np.array([[0.0, 0.0]]), 10.0) == [[0]]


class TestAccessMask:
    def _mask(self, *features, policy=DEFAULT_ACCESS_POLICY) -> AccessMask:
        return AccessMask.build(project_features(list(features), CHART), policy)

    def test_area_interior_plus_buffer(self):
        hospital = _feature(
            "h",
            "building",
            GeomType.POLYGON,
            _square(0, 0, 30),
            {"amenity": "hospital"},
        )
        mask = self._mask(hospital)
        pts = np.array([[0.0, 0.0], [54.0, 0.0], [56.0, 0.0]])
        assert mask.blocked(pts).tolist() == [True, True, False]
        assert mask.reasons(pts)[:2] == ["access_mask:healthcare"] * 2
        assert mask.source_ids["healthcare"] == ("h",)

    def test_point_and_line_buffers(self):
        school = _feature(
            "s", "poi", GeomType.POINT, [(0, 0)], {"amenity": "school"}
        )
        rail = _feature(
            "r",
            "railway",
            GeomType.LINE,
            [(-200, 100), (200, 100)],
            {"railway": "rail"},
        )
        mask = self._mask(school, rail)
        pts = np.array([[24.0, 0.0], [26.0, 0.0], [0.0, 93.0], [0.0, 91.0]])
        assert mask.query(pts).tolist() == [
            DEFAULT_ACCESS_POLICY.categories.index("education"),
            -1,
            DEFAULT_ACCESS_POLICY.categories.index("railway"),
            -1,
        ]

    def test_private_road_is_not_masked(self):
        road = _line(
            "p", [(0, 0), (100, 0)], highway="service", access="private"
        )
        assert not self._mask(road).blocked(np.array([[50.0, 0.0]]))[0]

    def test_dwelling_interior_only(self):
        house = _feature(
            "d",
            "building",
            GeomType.POLYGON,
            _square(0, 0, 5),
            {"building": "house"},
        )
        assert self._mask(house).blocked(
            np.array([[0, 0], [6, 0]])
        ).tolist() == [
            True,
            False,
        ]

    def test_mixed_buffers_in_one_category_are_exact(self):
        policy = AccessPolicy(
            (
                AccessRule("zone", TagQuery.of({"zone": "near"}), buffer_m=2.0),
                AccessRule("zone", TagQuery.of({"zone": "far"}), buffer_m=40.0),
            )
        )
        near = _feature(
            "n", "x", GeomType.LINE, [(0, 0), (0, 100)], {"zone": "near"}
        )
        far = _feature(
            "f", "x", GeomType.LINE, [(30, 0), (30, 100)], {"zone": "far"}
        )
        # The nearest line ("near", 5 m) misses; "far" (35 m < 40 m) covers.
        mask = self._mask(near, far, policy=policy)
        assert mask.blocked(np.array([[-5.0, 50.0]]))[0]

    def test_policy_hash_changes_with_rules(self):
        extra = AccessRule("custom", TagQuery.of({"amenity": "bar"}), 5.0)
        assert DEFAULT_ACCESS_POLICY.extended([extra]).hash() != (
            DEFAULT_ACCESS_POLICY.hash()
        )
        assert AccessRule.from_json(extra.to_json()) == extra


class TestFields:
    def test_coverage_and_road_density(self):
        block = _feature(
            "b",
            "building",
            GeomType.POLYGON,
            _square(12.5, 12.5, 12.5),
            {"building": "yes"},
        )
        road = _line("r", [(-100, 37.5), (100, 37.5)], highway="residential")
        fields = ScalarFields.build(
            project_features([block, road], CHART),
            np.array([-100.0, -100.0]),
            np.array([100.0, 100.0]),
            FieldConfig(),
        )
        grid = fields.grid
        ix = int((12.5 - grid.origin[0]) // grid.cell_m)
        iy = int((12.5 - grid.origin[1]) // grid.cell_m)
        assert fields.layers["building_density"][ix, iy] == pytest.approx(1.0)
        # 25 m of road in a 25 m cell: 25 / 625 m^-1 = 40 km/km^2.
        assert fields.layers["road_density"][ix, iy + 1] == pytest.approx(40.0)
        assert (
            fields.sample("urbanity", np.array([[12.5, 12.5]]))[0]
            > (fields.sample("urbanity", np.array([[-90.0, -90.0]]))[0])
        )


def _world(features) -> World:
    return World(
        "t", 1, False, DOMAIN, PARTITION.lod, MemorySource.of(features)
    )


class TestPartitionContext:
    def test_build_and_cache(self):
        road = _line("r", [(-100, 0), (100, 0)], highway="residential")
        world = _world([road])
        ctx = build_context(world, PARTITION)
        assert PARTITION in ctx.cells and len(ctx.cells) == 9
        assert ctx.roads.n_nodes == 2
        assert Capability.WALKABILITY in ctx.capabilities

        cache = ContextCache(capacity=1)
        first = cache.get(world, PARTITION)
        assert cache.get(world, PARTITION) is first
        other = ContextConfig(margin_m=30.0)
        assert cache.get(world, PARTITION, other) is not first
        assert len(cache) == 1

    def test_without_walkability_access_tags_are_ignored(self):
        road = _line(
            "p", [(0, 0), (50, 0)], highway="service", access="private"
        )
        world = World(
            "t",
            1,
            False,
            DOMAIN,
            PARTITION.lod,
            MemorySource.of([road], capabilities=[]),
        )
        assert build_context(world, PARTITION).roads.walkable.tolist() == [True]

    def test_rejects_wrong_lod(self):
        with pytest.raises(ValueError, match="partition lod"):
            build_context(_world([]), CellKey(0, 3, 2, 2))

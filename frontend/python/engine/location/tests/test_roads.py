"""Road profiles, the road network, its areas and grade line, and the road
sites cut from them: chunks owned by one partition, points on their anchors'
planes."""

import math

import numpy as np
import pytest
import shapely
from engine.location.local_frame import EARTH_RADIUS_M, LocalFrame
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement.models import SemanticRegion
from engine.location.placement.road_areas import LineKind, build_road_areas
from engine.location.placement.road_network import GradeConfig, RoadNetwork
from engine.location.placement.road_profiles import (
    SIDEWALK_M,
    RoadMarking,
    RoadStyle,
    is_trail,
    road_profile,
    road_reach_m,
)
from engine.location.placement.roads import (
    CHUNK_M,
    STREET_LABEL,
    RoadPayload,
    RoadSurface,
    road_sites,
)
from engine.planar import Area
from engine.utils.serialization import Serialization
from shapely.geometry import LineString, Point, Polygon

FRAME = LocalFrame(GlobalPosition(51.5, -0.1, 0.0), EARTH_RADIUS_M)
RESIDENTIAL = {"highway": "residential"}
SECONDARY = {"highway": "secondary"}
ONEWAY = {"highway": "secondary", "oneway": "yes", "name": "Main"}
SPAN = {"highway": "residential", "bridge": "yes", "layer": "1"}


def flat(points):
    return np.zeros(points.shape[0])


class Region:
    def __init__(self, lines):
        self.lines = [
            SemanticRegion(
                "road",
                GISFeature("road", "osm", i + 1, tags, "line", []),
                line=np.asarray(points, dtype=np.float64),
            )
            for i, (points, tags) in enumerate(lines)
        ]

    def regions_of_kind(self, kind):
        assert kind == "road"
        return self.lines


def _network(lines, base=None, water=None):
    return RoadNetwork(
        [(np.asarray(p, dtype=np.float64), t) for p, t in lines],
        base,
        water=water,
    )


def _areas(lines, base=None, water=None):
    areas = build_road_areas(_network(lines, base, water))
    areas.bind_heights(base or flat)
    return areas


def _crossroads():
    return [
        ([[-60, 0], [0, 0], [60, 0]], SECONDARY),
        ([[0, -50], [0, 0], [0, 50]], RESIDENTIAL),
    ]


def _dual_carriageway():
    """Two carriageways 12 m apart, crossed by a street."""
    return [
        ([[-80, -6], [80, -6]], ONEWAY),
        ([[80, 6], [-80, 6]], ONEWAY),
        ([[0, -60], [0, -6], [0, 6], [0, 60]], RESIDENTIAL),
    ]


def _shape(area: Area):
    """`area` as shapely geometry, which the tests check it with."""
    return shapely.union_all(_parts(area))


def _parts(area: Area) -> list[Polygon]:
    return [Polygon(p.rings()[0], p.rings()[1:]) for p in area.parts()]


def test_profiles_follow_the_road_class_and_its_tags():
    secondary = road_profile(SECONDARY)
    assert secondary.style == RoadStyle.MAJOR
    assert secondary.marking == RoadMarking.DASHED
    assert secondary.sidewalk_left and secondary.sidewalk_right
    assert road_profile({"highway": "primary"}).marking == RoadMarking.DOUBLE
    assert (
        road_profile({"highway": "primary", "oneway": "yes"}).marking
        == RoadMarking.NONE
    )
    lane = road_profile({"highway": "service"})
    assert lane.style == RoadStyle.LANE and not lane.sidewalk_left
    one_side = road_profile({"highway": "residential", "sidewalk": "left"})
    assert one_side.sidewalk_left and not one_side.sidewalk_right
    assert road_profile(
        {"highway": "residential", "sidewalk": "separate"}
    ).reach == pytest.approx(3.0)
    assert road_profile({"highway": "residential"}).reach == pytest.approx(
        3.0 + SIDEWALK_M
    )
    for painted in (
        {"highway": "track"},
        {"highway": "footway"},
        {"highway": "unclassified", "surface": "gravel"},
        {"highway": "residential", "tunnel": "yes"},
        {"highway": "pedestrian", "area": "yes"},
        {"highway": "trunk", "bridge": "yes", "layer": "1"},
        {"highway": "motorway_link", "bridge": "yes"},
        {"highway": "secondary", "bridge": "viaduct"},
    ):
        assert road_profile(painted) is None
    assert road_profile({"highway": "residential", "bridge": "yes"}) is not None
    assert road_profile({"highway": "unclassified"}).sidewalk_left
    assert is_trail({"highway": "track"})
    assert not is_trail({"highway": "track", "surface": "asphalt"})
    assert not is_trail({"highway": "footway"})
    assert road_reach_m({"highway": "footway"}) == pytest.approx(0.75)


def test_a_oneway_way_is_half_its_road_wide():
    both = road_profile(SECONDARY).half_width
    assert road_profile(ONEWAY).half_width == pytest.approx(0.5 * both)
    link = {"highway": "secondary_link", "oneway": "yes"}
    assert road_profile(link).half_width == pytest.approx(
        road_profile({"highway": "secondary_link"}).half_width
    )


def test_a_crossroads_is_one_junction_of_four_arms():
    network = _network(_crossroads())
    assert len(network.junctions) == 1
    np.testing.assert_allclose(network.junctions[0].point, [0.0, 0.0])
    assert len(network.junctions[0].arms) == 4


def test_streets_crossing_between_their_nodes_meet_at_a_junction():
    network = _network(
        [([[-40, 0], [40, 0]], RESIDENTIAL), ([[5, -40], [5, 40]], SECONDARY)]
    )
    assert len(network.junctions) == 1
    np.testing.assert_allclose(
        network.junctions[0].point, [5.0, 0.0], atol=1e-6
    )
    tee = _network(
        [([[-40, 0], [40, 0]], RESIDENTIAL), ([[10, 0], [10, 40]], RESIDENTIAL)]
    )
    assert len(tee.junctions) == 1
    np.testing.assert_allclose(tee.junctions[0].point, [10.0, 0.0], atol=1e-6)


def test_ways_joined_end_to_end_are_no_junction():
    network = _network(
        [([[0, 0], [30, 0]], RESIDENTIAL), ([[60, 0], [30, 0]], RESIDENTIAL)]
    )
    assert network.junctions == []


def test_the_carriageways_of_a_dual_carriageway_pair_into_a_median():
    network = _network(_dual_carriageway())
    half = road_profile(ONEWAY).half_width
    gap = 12.0 - 2.0 * half
    # The median runs from either end to the crossing street.
    assert network.medians.area == pytest.approx(
        gap * (160.0 - 2 * 0.2), rel=0.1
    )
    same_way = _network(
        [([[-80, -6], [80, -6]], ONEWAY), ([[-80, 6], [80, 6]], ONEWAY)]
    )
    assert same_way.medians.is_empty
    renamed = dict(ONEWAY, name="Other")
    assert _network(
        [([[-80, -6], [80, -6]], ONEWAY), ([[80, 6], [-80, 6]], renamed)]
    ).medians.is_empty


def test_areas_cover_the_roads_once_and_leave_the_median_as_an_island():
    areas = _areas(_dual_carriageway())
    styles = list(areas.styles.values())
    total = sum(g.area for g in styles)
    assert total == pytest.approx(areas.carriageway.area, rel=1e-6)
    for i in range(len(styles)):
        for j in range(i + 1, len(styles)):
            assert styles[i].intersection(styles[j]).area < 1e-3
    assert areas.carriageway.intersection(areas.sidewalks).area < 1e-3
    islands = Area.union_all([areas.paved_islands, areas.green_islands])
    assert areas.carriageway.intersection(islands).area < 1e-3
    assert areas.sidewalks.intersection(islands).area < 1e-3
    # No sidewalk in the median, which is the island.
    assert areas.sidewalks.intersection(Area.box(-70, -3, 70, 3)).area < 1e-3
    assert not islands.is_empty
    # The street crossing it cuts the median in two.
    assert len(_parts(islands)) == 2


def test_sidewalks_run_unbroken_round_a_junction_corner():
    areas = _areas(_crossroads())
    # One sidewalk per quadrant, each wrapping its corner.
    assert len(_parts(areas.sidewalks)) == 4
    for sx in (-1, 1):
        for sy in (-1, 1):
            corner = Point(sx * 30.0, sy * 30.0)
            near = [
                p for p in _parts(areas.sidewalks) if p.distance(corner) < 30.0
            ]
            assert len(near) == 1


def test_one_crossing_per_mouth_inside_the_carriageway():
    areas = _areas(_crossroads())
    assert not areas.crossings.is_empty
    assert areas.crossings.difference(areas.carriageway).area < 1e-6
    # The bars of one mouth lie in one strip across its arm.
    mouths = _parts(areas.crossings.buffer(0.6).buffer(-0.5))
    assert len(mouths) == 4
    centres = np.array([m.centroid.coords[0] for m in mouths])
    # On the four arms, clear of the junction's middle.
    assert np.all(np.min(np.abs(centres), axis=1) < 1.0)
    assert np.all(np.max(np.abs(centres), axis=1) > 5.0)


@pytest.mark.parametrize("apart", [7.0, 13.0])
def test_two_dual_carriageways_are_crossed_at_their_outer_mouths_only(apart):
    north = {"highway": "secondary", "oneway": "yes", "name": "North"}
    east = {"highway": "secondary", "oneway": "yes", "name": "East"}
    areas = _areas(
        [
            ([[-80, -apart], [80, -apart]], east),
            ([[80, apart], [-80, apart]], east),
            ([[apart, -80], [apart, 80]], north),
            ([[-apart, 80], [-apart, -80]], north),
        ]
    )
    mouths = _parts(areas.crossings.buffer(0.6).buffer(-0.5))
    centres = np.array([m.centroid.coords[0] for m in mouths])
    # One per carriageway leaving the complex, none between the carriageways.
    assert len(mouths) == 8
    assert np.all(np.max(np.abs(centres), axis=1) > apart + 2.0)


def test_centre_lines_stop_short_of_junctions():
    areas = _areas(_crossroads())
    marks = [line for line in areas.lines if line.kind == LineKind.DASHED]
    assert marks
    for line in marks:
        assert np.min(np.linalg.norm(line.points, axis=1)) > 5.0


def test_kerbs_follow_the_sidewalks_and_edges_the_open_road():
    areas = _areas(
        [
            ([[-40, 0], [40, 0]], RESIDENTIAL),
            ([[40, 0], [80, 0]], {"highway": "service"}),
        ]
    )
    kinds = {line.kind & ~LineKind.RAISED for line in areas.lines}
    assert LineKind.KERB in kinds and LineKind.EDGE in kinds
    for line in areas.lines:
        if line.kind == LineKind.KERB | LineKind.RAISED:
            assert np.all(line.points[:, 0] < 41.0 + 2.0 * SIDEWALK_M)


def _river(base_of_water=0.0, bank=1.0):
    """The ground's base relief: a river 20 m wide across x, y in
    [-30, -10]."""

    def base(points):
        y = points[:, 1]
        return np.where((y > -30.0) & (y < -10.0), base_of_water, bank)

    return base


def test_a_bridge_humps_over_the_water_and_ramps_at_the_grade():
    grade = GradeConfig()
    lines = [
        ([[0, 40], [0, 0], [0, -5]], RESIDENTIAL),
        ([[0, -5], [0, -35]], SPAN),
        ([[0, -35], [0, -80]], RESIDENTIAL),
    ]
    network = _network(lines, _river())
    span = next(w for w in network.ways if w.span)
    deck = max(grade.clearance_m, 1.0 + grade.bank_m)
    assert span.lift.min() >= deck - 1.0 - 1e-6
    crown = min(grade.crown_share * 30.0, grade.crown_max_m)
    assert span.lift.max() == pytest.approx(deck + crown, abs=0.05)
    for way in network.ways:
        if way.span:
            continue
        height = way.lift + 1.0
        steps = np.linalg.norm(np.diff(way.points, axis=0), axis=1)
        assert np.all(np.abs(np.diff(height)) <= grade.grade * steps + 1e-6)
        # Each ramp reaches the ground before its far end.
        assert way.lift[0] == 0.0 or way.lift[-1] == 0.0


def test_a_street_passing_near_a_bridge_stays_on_the_ground():
    lines = [
        ([[0, 0], [0, -40]], SPAN),
        ([[0, 0], [0, 60]], RESIDENTIAL),
        ([[0, -40], [0, -100]], RESIDENTIAL),
        ([[25, 60], [25, -100]], RESIDENTIAL),
    ]
    network = _network(lines, _river())
    parallel = next(
        w for w in network.ways if np.allclose(w.points[:, 0], 25.0)
    )
    assert np.all(parallel.lift == 0.0)


def test_a_flyover_crossing_a_street_is_hidden_not_humped():
    flyover = {"highway": "secondary", "bridge": "yes", "layer": "1"}
    network = _network(
        [([[-40, 0], [40, 0]], RESIDENTIAL), ([[0, -40], [0, 40]], flyover)]
    )
    assert len(network.ways) == 1 and not network.ways[0].span


def _river_water(points):
    """The signed distance to `_river`'s water, negative inside."""
    y = points[:, 1]
    return np.maximum(y + 10.0, -30.0 - y)


def _bridge_over_river_and_street():
    """A bridge crossing the river, then a street on its far bank between
    nodes."""
    return [
        ([[0, 150], [0, 0]], RESIDENTIAL),
        ([[0, 0], [0, -60]], SPAN),
        ([[0, -60], [0, -200]], RESIDENTIAL),
        ([[-40, -45], [40, -45]], RESIDENTIAL),
    ]


def test_a_bridge_over_water_and_a_street_is_elevated_and_clears_the_street():
    grade = GradeConfig()
    base = _river()
    network = _network(_bridge_over_river_and_street(), base, _river_water)
    assert len(network.ways) == 4
    span = next(w for w in network.ways if w.span)
    assert span.elevated
    street = next(w for w in network.ways if np.allclose(w.points[:, 1], -45.0))
    assert not street.elevated and np.all(street.lift == 0.0)
    at = int(np.argmin(np.abs(span.points[:, 1] + 45.0)))
    assert span.lift[at] >= grade.street_clearance_m + grade.deck_m - 1e-6
    for way in network.ways:
        if way.span or way is street:
            continue
        steps = np.linalg.norm(np.diff(way.points, axis=0), axis=1)
        assert np.all(
            np.abs(np.diff(way.lift + base(way.points)))
            <= grade.grade * steps + 1e-6
        )


def _shifted(lines, dx, dy):
    return [(np.asarray(p, dtype=np.float64) + [dx, dy], t) for p, t in lines]


@pytest.mark.parametrize(
    "window",
    [(-40, -40, 40, 40), (150, -30, 230, 50), (-30, -260, 30, -160)],
)
def test_a_windows_areas_are_the_whole_networks_inside_it(window):
    base = _river()
    lines = (
        _crossroads()
        + _shifted(_dual_carriageway(), 190.0, 0.0)
        + _shifted(_bridge_over_river_and_street(), 0.0, -60.0)
    )
    network = _network(lines, base, _river_water)
    whole = build_road_areas(network)
    cell = shapely.box(*window)
    part = build_road_areas(network, window=np.asarray(cell.exterior.coords))
    assert len(part.ways) < len(whole.ways)
    assert len(part.layers) == len(whole.layers)
    for a, b in zip(whole.layers, part.layers, strict=True):
        for name in ("carriageway", "sidewalks", "paved_islands"):
            mine = _shape(getattr(a, name)).intersection(cell)
            theirs = _shape(getattr(b, name)).intersection(cell)
            assert mine.symmetric_difference(theirs).area < 1e-6, name
        for kind in {line.kind for line in a.lines}:

            def length(areas, kind=kind):
                return sum(
                    LineString(line.points).intersection(cell).length
                    for line in areas.lines
                    if line.kind == kind and line.points.shape[0] >= 2
                )

            assert length(b) == pytest.approx(length(a), abs=1e-6)


def test_an_elevated_deck_is_its_own_layer_over_the_street():
    base = _river()
    areas = _areas(_bridge_over_river_and_street(), base, _river_water)
    assert areas.elevated is not None
    under = (0.0, -45.0)
    assert areas.carriageway.contains(*under)
    assert areas.elevated.decks.contains(*under)
    assert not areas.decks.contains(*under)
    p = np.array([[0.0, -45.0]])
    assert areas.heights(p, base(p), np.zeros(1, dtype=bool))[
        0
    ] == pytest.approx(1.0, abs=1e-3)
    assert (
        areas.elevated.heights(p, base(p), np.ones(1, dtype=bool))[0]
        > 1.0 + 5.0 - 1e-6
    )
    kinds = {line.kind & ~LineKind.RAISED for line in areas.elevated.lines}
    assert LineKind.DECK_EDGE in kinds and LineKind.ABUTMENT in kinds
    street = _shape(areas.carriageway.buffer(1.0))
    for line in areas.elevated.lines:
        if line.kind == LineKind.PIER:
            assert not street.intersects(LineString(line.points))
    heights = []
    for site in road_sites(areas, FRAME, None, base):
        points, z = _plane_points(site)
        heights += list(z[np.linalg.norm(points - [0.0, -45.0], axis=1) < 3.0])
    assert min(heights) < 1.2 and max(heights) >= 6.0 - 1e-6


def test_a_layer_draws_only_the_medians_of_its_own_carriageways():
    dual = [
        ([[-300, 194], [-140, 194]], ONEWAY),
        ([[-140, 206], [-300, 206]], ONEWAY),
    ]
    areas = _areas(
        _bridge_over_river_and_street() + dual, _river(), _river_water
    )
    assert areas.elevated is not None
    for layer in areas.layers:
        islands = Area.union_all([layer.paved_islands, layer.green_islands])
        assert islands.contains(-220.0, 200.0) == (layer is areas)
    near = Area.disc(-220.0, 200.0, 20.0)
    assert areas.elevated.raised.intersection(near).is_empty


def test_heights_run_on_smoothly_across_a_junction_on_a_ramp():
    base = _river()
    lines = _bridge_over_river_and_street()
    lines[0] = ([[0, 150], [0, 20], [0, 0]], RESIDENTIAL)
    lines.append(([[-40, 20], [0, 20], [40, 20]], RESIDENTIAL))
    areas = _areas(lines, base, _river_water)
    cross = next(
        w for w in areas.network.ways if np.allclose(w.points[:, 1], 20.0)
    )
    assert cross.lift.max() > 1.0
    step = 0.25
    g = np.arange(-15.0, 15.0 + 1e-9, step)
    gx, gy = np.meshgrid(g, g + 20.0)
    pts = np.column_stack([gx.ravel(), gy.ravel()])
    inside = areas.carriageway.contains_xy(pts)
    z = areas.heights(pts, base(pts), np.zeros(pts.shape[0], dtype=bool))
    z, inside = z.reshape(gx.shape), inside.reshape(gx.shape)
    for axis in (0, 1):
        both = (
            inside[:-1] & inside[1:]
            if axis == 0
            else inside[:, :-1] & inside[:, 1:]
        )
        jumps = np.abs(np.diff(z, axis=axis))[both]
        # A 6% grade climbs 1.5 cm per step; nearest-point lookups jumped
        # tens of centimetres where arms of different lifts met.
        assert jumps.max() < 0.03


def test_a_ramp_and_its_deck_meet_without_a_gap_where_the_road_bends():
    lines = _bridge_over_river_and_street()
    # The ramp leaves the deck 8 degrees off its line.
    lines[0] = ([[21, 150], [0, 0]], RESIDENTIAL)
    areas = _areas(lines, _river(), _river_water)
    ground = _shape(areas.pavement)
    deck = _shape(
        Area.union_all([areas.elevated.carriageway, areas.elevated.sidewalks])
    )
    reach = road_profile(RESIDENTIAL).reach - 0.2
    g = np.linspace(-reach, reach, 41)
    gx, gy = np.meshgrid(g, np.linspace(-1.5, 1.5, 13))
    pts = np.column_stack([gx.ravel(), gy.ravel()])
    covered = shapely.contains_xy(
        ground.buffer(0.01), pts[:, 0], pts[:, 1]
    ) | shapely.contains_xy(deck.buffer(0.01), pts[:, 0], pts[:, 1])
    assert covered.all()
    joint = Point(0.0, 0.0).buffer(12.0)
    assert ground.intersection(deck).intersection(joint).area < 0.05
    for line in areas.lines:
        if line.kind & ~LineKind.RAISED == LineKind.EDGE:
            assert not deck.buffer(0.05).intersects(LineString(line.points))


def test_a_road_split_into_two_ways_at_a_bend_keeps_its_sidewalks_whole():
    areas = _areas(
        [
            ([[-60, 0], [0, 0]], RESIDENTIAL),
            ([[0, 0], [60, 60 * math.tan(math.radians(25.0))]], RESIDENTIAL),
        ]
    )
    for side in _parts(areas.sidewalks):
        assert not side.interiors
    assert len(_parts(areas.sidewalks)) == 2


def test_a_deck_ending_just_past_a_street_carries_its_ramp_clear_of_it():
    lines = _bridge_over_river_and_street()
    # OSM ends the bridge 5 m past the street it passes over.
    lines[1] = ([[0, 0], [0, -50]], SPAN)
    lines[2] = ([[0, -50], [0, -200]], RESIDENTIAL)
    areas = _areas(lines, _river(), _river_water)
    network = areas.network
    street = next(
        i
        for i, w in enumerate(network.ways)
        if np.allclose(w.points[:, 1], -45.0)
    )
    assert street in areas.ways
    reach = road_profile(RESIDENTIAL).reach
    ramp = [
        network.ways[i]
        for i in areas.ways
        if i != street and network.ways[i].points[:, 1].max() < -40.0
    ]
    assert len(ramp) == 1
    # The ground keeps the ramp only where its pavement is clear of the
    # street's, and the deck carries the rest.
    assert ramp[0].points[:, 1].max() <= -45.0 - 2.0 * reach - 1.0 + 1e-6
    deck = _shape(
        Area.union_all([areas.elevated.carriageway, areas.elevated.sidewalks])
    )
    assert deck.contains(LineString([[0, -40], [0, ramp[0].points[0, 1]]]))
    road = LineString([[0, -30], [0, -80]])
    for line in areas.elevated.lines:
        if line.kind & ~LineKind.RAISED == LineKind.DECK_EDGE:
            assert not road.intersects(LineString(line.points))


def test_no_edge_stands_across_a_ramp_where_it_runs_onto_a_deck():
    areas = _areas(_bridge_over_river_and_street(), _river(), _river_water)
    deck = _shape(areas.elevated.carriageway.buffer(0.05))
    for line in areas.lines:
        if line.kind & ~LineKind.RAISED == LineKind.EDGE:
            assert not deck.intersects(LineString(line.points))


def test_a_street_beside_a_ramp_it_does_not_meet_is_not_lifted():
    base = _river()
    areas = _areas(_bridge_over_river_and_street(), base, _river_water)
    # The far ramp starts at the span's end, 15 m past the street.
    across = np.array(
        [[x, -45.0 + dy] for x in (-6.0, 0.0, 6.0) for dy in (-3.0, 0.0, 3.0)]
    )
    z = areas.heights(
        across, base(across), np.zeros(across.shape[0], dtype=bool)
    )
    np.testing.assert_allclose(z, 1.0, atol=1e-6)


def test_a_flyover_over_dry_streets_stays_hidden():
    flyover = {"highway": "secondary", "bridge": "yes", "layer": "1"}
    lines = [([[-40, 0], [40, 0]], RESIDENTIAL), ([[0, -40], [0, 40]], flyover)]
    network = _network(lines, flat, lambda p: np.full(p.shape[0], 50.0))
    assert len(network.ways) == 1 and not network.ways[0].elevated


def test_a_deck_is_level_across_and_carries_railings():
    lines = [
        ([[0, 40], [0, -5]], RESIDENTIAL),
        ([[0, -5], [0, -35]], SPAN),
        ([[0, -35], [0, -80]], RESIDENTIAL),
    ]
    base = _river()
    areas = _areas(lines, base)
    assert not areas.decks.is_empty
    across = np.array([[-4.0, -20.0], [0.0, -20.0], [4.0, -20.0]])
    on = areas.decks.contains_xy(across)
    assert np.all(on)
    z = areas.heights(across, base(across), on)
    assert np.ptp(z) < 1e-6 and z[0] > 1.5
    kinds = {line.kind & ~LineKind.RAISED for line in areas.lines}
    assert LineKind.DECK_EDGE in kinds and LineKind.ABUTMENT in kinds


def _plane_points(site):
    """A site's vertices back in the frame's local meters, as the client
    projects them back onto the sphere, with their heights."""
    payload = site.payload
    up = np.array([payload.anchor_x, payload.anchor_y, payload.anchor_z])
    east = np.cross([0.0, 0.0, 1.0], up)
    east /= np.linalg.norm(east)
    north = np.cross(up, east)
    flat3 = np.asarray(payload.vertices, dtype=np.float64).reshape(-1, 3)
    directions = (
        up + (flat3[:, :1] * east + flat3[:, 1:2] * north) / FRAME.radius_m
    )
    directions /= np.linalg.norm(directions, axis=1, keepdims=True)
    offset = (directions - FRAME.up) * FRAME.radius_m
    return offset @ FRAME.basis[:, :2], flat3[:, 2]


def test_sites_are_chunks_whose_triangles_tile_the_surfaces():
    areas = _areas(_crossroads())
    sites = road_sites(areas, FRAME, None, flat)
    assert all(s.label == STREET_LABEL for s in sites)
    area = 0.0
    for site in sites:
        points, heights = _plane_points(site)
        assert (
            np.ptp(points[:, 0]) <= CHUNK_M + 1e-3
            and np.ptp(points[:, 1]) <= CHUNK_M + 1e-3
        )
        np.testing.assert_allclose(heights, 0.0, atol=1e-6)
        tris = np.asarray(site.payload.triangles).reshape(-1, 3)
        assert len(site.payload.surfaces) == tris.shape[0]
        a, b, c = points[tris[:, 0]], points[tris[:, 1]], points[tris[:, 2]]
        cross = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (
            b[:, 1] - a[:, 1]
        ) * (c[:, 0] - a[:, 0])
        assert np.all(cross > 0.0)
        surfaces = np.asarray(site.payload.surfaces)
        area += 0.5 * cross[surfaces != RoadSurface.MARKING].sum()
    expected = Area.union_all(
        [areas.carriageway, areas.sidewalks, areas.paved_islands]
    ).area
    assert area == pytest.approx(expected, rel=2e-3)


def test_a_partition_owns_the_chunks_inside_it_and_seams_meet():
    areas = _areas(_crossroads())
    west = np.array(
        [[-200.0, -200.0], [0.5, -200.0], [0.5, 200.0], [-200.0, 200.0]]
    )
    east = np.array(
        [[0.5, -200.0], [200.0, -200.0], [200.0, 200.0], [0.5, 200.0]]
    )
    mine = road_sites(areas, FRAME, west, flat)
    theirs = road_sites(areas, FRAME, east, flat)
    xs_mine = np.concatenate([_plane_points(s)[0][:, 0] for s in mine])
    xs_theirs = np.concatenate([_plane_points(s)[0][:, 0] for s in theirs])
    assert xs_mine.max() <= 0.5 + 2e-3 and xs_theirs.min() >= 0.5 - 2e-3
    seam_mine = np.concatenate([_plane_points(s)[0] for s in mine])
    seam_mine = seam_mine[np.abs(seam_mine[:, 0] - 0.5) < 2e-3]
    seam_theirs = np.concatenate([_plane_points(s)[0] for s in theirs])
    seam_theirs = seam_theirs[np.abs(seam_theirs[:, 0] - 0.5) < 2e-3]
    assert seam_mine.shape[0] > 0
    gaps = np.min(
        np.linalg.norm(seam_mine[:, None] - seam_theirs[None], axis=2), axis=1
    )
    assert np.all(gaps < 0.02)


def test_neighbouring_partitions_see_the_same_roads_through_context():
    lines = [(np.array(p, dtype=np.float64), t) for p, t in _crossroads()]
    region = Region(lines[:1])
    alone = RoadNetwork.from_region(region)
    assert alone.junctions == []
    seen = RoadNetwork.from_region(region, context=lines)
    assert len(seen.ways) == 2 and len(seen.junctions) == 1


def test_payloads_round_trip_and_points_land_where_they_were_placed():
    areas = _areas([([[1000.0, 400.0], [1030.0, 420.0]], RESIDENTIAL)])
    sites = road_sites(areas, FRAME, None, lambda p: np.full(p.shape[0], 2.0))
    assert sites
    for site in sites:
        assert isinstance(site.payload, RoadPayload)
        data = Serialization.serialize(site.payload)
        assert (
            Serialization.serialize(Serialization.deserialize("road", data))
            == data
        )
        points, heights = _plane_points(site)
        np.testing.assert_allclose(heights, 2.0, atol=1e-5)
        road = LineString([(1000.0, 400.0), (1030.0, 420.0)]).buffer(10.0)
        assert np.all(shapely.contains_xy(road, points[:, 0], points[:, 1]))


def test_paths_and_tracks_grow_no_road():
    areas = _areas(
        [
            ([[0, 0], [50, 0]], {"highway": "track"}),
            ([[0, 5], [50, 5]], {"highway": "footway"}),
        ]
    )
    assert road_sites(areas, FRAME, None, flat) == []

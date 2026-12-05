"""House lots the client dresses, and houses along empty residential streets."""

import struct

import numpy as np
from engine.location.local_frame import EARTH_RADIUS_M, LocalFrame
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement import scatter_region
from engine.location.placement.buildings import BUILDING_ARCHETYPE, BuildingKind
from engine.location.placement.footprint import footprints_overlap
from engine.location.placement.lots import (
    ALL_SIDES,
    LOT_LABEL,
    MIN_FRONT_M,
    LotFence,
    _lot_footprint,
    cut_lot,
    front_side,
)
from engine.location.placement.models import GENERIC_REGION, SemanticRegion
from engine.location.testing import content_config
from engine.utils.serialization import Serialization

_FRAME = LocalFrame(GlobalPosition(30.0, 120.0, 0.0), EARTH_RADIUS_M)
_BOUNDS = (np.array([-100.0, -100.0]), np.array([300.0, 300.0]))


def _lonlat(points):
    return [
        tuple(float(v) for v in _FRAME.to_latlon([[e, n]])[0])
        for e, n in points
    ]


def _polygon(kind, osm_id, tags, e0, n0, e1, n1):
    corners = [(e0, n0), (e0, n1), (e1, n1), (e1, n0), (e0, n0)]
    return GISFeature(kind, "way", osm_id, tags, "polygon", _lonlat(corners))


def _road(osm_id, points, highway="residential"):
    return GISFeature(
        "road", "way", osm_id, {"highway": highway}, "line", _lonlat(points)
    )


def _scatter(features, cfg=None):
    lo, hi = _BOUNDS
    ring = np.array(
        [
            [lo[0], lo[1]],
            [lo[0], hi[1]],
            [hi[0], hi[1]],
            [hi[0], lo[1]],
            [lo[0], lo[1]],
        ]
    )
    generic = SemanticRegion(
        GENERIC_REGION,
        GISFeature(GENERIC_REGION, "synthetic", 0, {}, "polygon", []),
        ring=ring,
    )
    return scatter_region(
        features, _FRAME, cfg or content_config(), generic_region=generic
    )


def _houses(result):
    return [
        mesh
        for mesh in result.meshes
        if mesh.archetype == BUILDING_ARCHETYPE
        and mesh.payload.kind == int(BuildingKind.HOUSE)
    ]


def _lot_world_corners(mesh):
    x0, y0, x1, y1 = mesh.payload.lot
    c, s = np.cos(mesh.yaw), np.sin(mesh.yaw)
    local = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    return mesh.center + local @ np.array([[c, s], [-s, c]])


def _road_distance(points, a, b):
    d = b - a
    t = np.clip(((points - a) @ d) / (d @ d), 0.0, 1.0)
    return np.linalg.norm(points - (a + t[:, None] * d), axis=1)


def test_the_front_side_faces_the_front_edge():
    ring = np.array([[-4, -3], [4, -3], [4, 3], [-4, 3]], dtype=float)
    assert [front_side(ring, i) for i in range(4)] == [0, 1, 2, 3]
    assert front_side(ring, 255) == 0


def test_cutting_moves_the_side_a_box_faces_and_refuses_to_crowd_the_house():
    house = (np.array([-4.0, -3.0]), np.array([4.0, 3.0]))
    lot = (np.array([-8.0, -9.0]), np.array([8.0, 10.0]))
    margins = np.array([MIN_FRONT_M, 0.4, 0.4, 0.4])
    # A road strip in front, sampled from corner to corner: the front moves, the sides stay.
    strip = [
        (np.array([x - 0.4, -9.4]), np.array([x + 0.4, -7.6]))
        for x in np.arange(-8.0, 8.5, 1.0)
    ]
    lo, hi = cut_lot(*lot, *house, strip, margins)
    np.testing.assert_allclose(lo, [-8.0, -7.6])
    np.testing.assert_allclose(hi, [8.0, 10.0])
    # A neighbour's corner behind and to the right goes by the cheaper of the two sides it could.
    lo, hi = cut_lot(
        *lot, *house, [(np.array([6.0, 8.0]), np.array([12.0, 14.0]))], margins
    )
    assert hi[1] == 8.0 and hi[0] == 8.0
    # Something right against the house's front leaves no room for a path: no lot.
    assert (
        cut_lot(
            *lot,
            *house,
            [(np.array([-1.0, -4.5]), np.array([1.0, -3.5]))],
            margins,
        )
        is None
    )


def test_houses_get_lots_clear_of_the_road_and_each_other_and_the_payload_carries_them():
    residential = _polygon(
        "landuse", 10, {"landuse": "residential"}, 0.0, 0.0, 200.0, 120.0
    )
    road = _road(11, [(-50.0, 0.0), (250.0, 0.0)])
    # 9 m wide, 5 m apart: their gardens meet between them.
    houses = [
        _polygon(
            "building",
            100 + i,
            {"building": "house"},
            20.0 + 14.0 * i,
            12.0,
            29.0 + 14.0 * i,
            19.0,
        )
        for i in range(5)
    ]
    traced_only = content_config()
    traced_only.max_infill_houses = 0
    result = _scatter([residential, road, *houses], traced_only)
    traced = _houses(result)
    assert len(traced) == 5
    lots = [m for m in traced if m.payload.lot]
    assert len(lots) == 5
    a, b = np.array([-50.0, 0.0]), np.array([250.0, 0.0])
    road_half = 3.0  # a residential street's default 6 m width
    for mesh in lots:
        corners = _lot_world_corners(mesh)
        # The lot keeps off the pavement but reaches toward it, and holds its house.
        assert _road_distance(corners, a, b).min() >= road_half
        ring = np.asarray(mesh.payload.ring).reshape(-1, 2)
        x0, y0, x1, y1 = mesh.payload.lot
        assert x0 < ring[:, 0].min() and x1 > ring[:, 0].max()
        assert y0 < ring[:, 1].min() and y1 > ring[:, 1].max()
        assert mesh.payload.front_fence in (LotFence.PICKET, LotFence.HEDGE)
        assert mesh.payload.rest_fence in (LotFence.PICKET, LotFence.HEDGE)
        assert 0 < mesh.payload.fence_sides <= ALL_SIDES
        data = Serialization.serialize(mesh.payload)
        count = len(mesh.payload.ring)
        offset = struct.calcsize("<iBBBBIi") + 4 * count
        assert struct.unpack_from("<i4f", data, offset)[0] == 4
        assert len(data) == offset + struct.calcsize("<i4fBBB")
    # Neighbouring lots share at most their boundary, and the shared side is fenced once.
    footprints = [
        _lot_footprint(
            m.center,
            m.yaw,
            np.array(m.payload.lot[:2]),
            np.array(m.payload.lot[2:]),
        )
        for m in lots
    ]
    shrunk = [
        _lot_footprint(
            m.center,
            m.yaw,
            np.array(m.payload.lot[:2]) + 0.05,
            np.array(m.payload.lot[2:]) - 0.05,
        )
        for m in lots
    ]
    for i in range(len(lots)):
        for j in range(i + 1, len(lots)):
            assert not footprints_overlap(shrunk[i], shrunk[j])
    assert any(m.payload.fence_sides != ALL_SIDES for m in lots)
    # Nothing scattered later stands in a garden.
    for mesh in result.meshes:
        if mesh.archetype == BUILDING_ARCHETYPE:
            continue
        for footprint in footprints:
            assert not footprints_overlap(
                footprint,
                _lot_footprint(
                    mesh.center,
                    mesh.yaw,
                    np.array([-0.01, -0.01]),
                    np.array([0.01, 0.01]),
                ),
            )


def test_empty_residential_streets_fill_with_houses_facing_them():
    residential = _polygon(
        "landuse", 20, {"landuse": "residential"}, 0.0, -60.0, 240.0, 60.0
    )
    street = _road(21, [(-50.0, 0.0), (290.0, 0.0)])
    track = _road(22, [(120.0, -60.0), (120.0, -20.0)], highway="track")
    # A bigger road gets houses only through residential landuse, and a park keeps its frontage.
    tertiary = _road(23, [(-50.0, 200.0), (290.0, 200.0)], highway="tertiary")
    park = _polygon(
        "leisure", 24, {"leisure": "park"}, 250.0, -40.0, 300.0, 40.0
    )
    result = _scatter([residential, street, track, tertiary, park])
    houses = _houses(result)
    assert len(houses) >= 12
    north = [m for m in houses if m.center[1] > 0.0]
    south = [m for m in houses if m.center[1] < 0.0]
    assert len(north) >= 5 and len(south) >= 5
    # A residential street has houses past the landuse OSM tagged, up to the park.
    assert any(m.center[0] < 0.0 for m in houses)
    for mesh in houses:
        assert -50.0 < mesh.center[0] < 250.0
        assert 6.0 < abs(mesh.center[1]) < 20.0
        assert mesh.payload.lot
        # The front edge's outward normal points at the street.
        local = np.asarray(mesh.payload.ring).reshape(-1, 2)
        i = mesh.payload.front
        d = local[(i + 1) % len(local)] - local[i]
        c, s = np.cos(mesh.yaw), np.sin(mesh.yaw)
        out = np.array([d[1], -d[0]]) @ np.array([[c, s], [-s, c]])
        assert out[1] * np.sign(mesh.center[1]) < 0.0
    # No two houses or lots overlap.
    lots = [
        _lot_footprint(
            m.center,
            m.yaw,
            np.array(m.payload.lot[:2]) + 0.05,
            np.array(m.payload.lot[2:]) - 0.05,
        )
        for m in houses
    ]
    for i in range(len(lots)):
        for j in range(i + 1, len(lots)):
            assert not footprints_overlap(lots[i], lots[j])
    assert not any(m.label == "simple_cottage" for m in result.meshes)

    capped = content_config()
    capped.max_infill_houses = 3
    assert (
        len(
            _houses(
                _scatter([residential, street, track, tertiary, park], capped)
            )
        )
        == 3
    )


def test_no_cottages_squeeze_in_beside_a_block_of_flats():
    street = _road(41, [(-50.0, 0.0), (290.0, 0.0)])
    flats = _polygon(
        "building", 42, {"building": "apartments"}, 100.0, 12.0, 160.0, 26.0
    )
    houses = [m for m in _houses(_scatter([street, flats])) if m.payload.lot]
    assert houses
    corners = np.array([[100.0, 12.0], [160.0, 26.0]])
    for mesh in houses:
        nearest = np.clip(mesh.center, corners[0], corners[1])
        assert np.linalg.norm(mesh.center - nearest) > 20.0


def test_houses_and_lots_are_the_same_every_time():
    residential = _polygon(
        "landuse", 30, {"landuse": "residential"}, 0.0, -50.0, 160.0, 50.0
    )
    street = _road(31, [(-20.0, 0.0), (180.0, 0.0)])
    a = _houses(_scatter([residential, street]))
    b = _houses(_scatter([residential, street]))
    assert [(tuple(m.center), m.payload) for m in a] == [
        (tuple(m.center), m.payload) for m in b
    ]
    assert all(m.label != LOT_LABEL for m in a)

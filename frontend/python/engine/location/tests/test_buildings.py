"""OSM footprints as the building payloads the client's grammar grows."""

import struct

import numpy as np
import pytest
from engine.location.placement.buildings import (
    BUILDING_ARCHETYPE,
    MAX_POINTS,
    NO_FRONT,
    BuildingKind,
    RoofKind,
    building_kind,
    building_levels,
    building_seed,
    clean_ring,
    front_edge,
    grow_scattered_houses,
    house_ring,
    house_seed,
    plan_building,
)
from engine.location.placement.models import PlacedMesh
from engine.utils.serialization import Serialization

NO_ROADS = (np.zeros((0, 2)), np.zeros((0, 2)))


def _area(ring):
    return 0.5 * np.sum(
        ring[:, 0] * np.roll(ring[:, 1], -1)
        - np.roll(ring[:, 0], -1) * ring[:, 1]
    )


def test_rings_are_opened_turned_counterclockwise_and_lose_their_jitter():
    clockwise = np.array(
        [[0, 0], [0, 8], [5, 8.1], [10, 8], [10, 0], [0, 0]], dtype=float
    )
    ring = clean_ring(clockwise)
    assert len(ring) == 4
    assert _area(ring) > 0
    many = (
        np.column_stack(
            [
                np.cos(np.linspace(0, 2 * np.pi, 300, endpoint=False)),
                np.sin(np.linspace(0, 2 * np.pi, 300, endpoint=False)),
            ]
        )
        * 30.0
    )
    assert len(clean_ring(many)) <= MAX_POINTS


def test_kinds_levels_and_roofs_follow_the_tags_then_the_size():
    assert building_kind({"building": "house"}, 160) == BuildingKind.HOUSE
    assert (
        building_kind({"building": "apartments"}, 400)
        == BuildingKind.APARTMENTS
    )
    assert (
        building_kind({"building": "greenhouse"}, 2000)
        == BuildingKind.GREENHOUSE
    )
    assert (
        building_kind({"building": "kindergarten"}, 1400) == BuildingKind.CIVIC
    )
    assert building_kind({"building": "yes"}, 20) == BuildingKind.SHED
    assert building_kind({"building": "yes"}, 120) == BuildingKind.HOUSE
    assert building_kind({"building": "yes"}, 600) == BuildingKind.CIVIC
    assert (
        building_levels({"building:levels": "7"}, BuildingKind.HOUSE, 100, 0)
        == 7
    )
    assert building_levels({"height": "12 m"}, BuildingKind.HOUSE, 100, 0) == 4
    assert all(
        4 <= building_levels({}, BuildingKind.APARTMENTS, 400, s) <= 6
        for s in range(10)
    )
    assert building_seed(42) == building_seed(42) != building_seed(43)


def test_the_front_is_the_edge_facing_the_nearest_road():
    ring = np.array([[0, 0], [10, 0], [10, 8], [0, 8]], dtype=float)
    # A road along y = 20 faces edge 2, from (10, 8) to (0, 8).
    assert (
        front_edge(ring, np.array([[-50.0, 20.0]]), np.array([[50.0, 20.0]]))
        == 2
    )
    assert (
        front_edge(ring, np.array([[-50.0, 500.0]]), np.array([[50.0, 500.0]]))
        == 0
    )
    assert front_edge(ring, *NO_ROADS) == 0


def test_the_payload_codes_the_footprint_along_its_long_axis_as_the_client_reads_it():
    # A 20 x 8 footprint turned 30 degrees, at (100, 50).
    yaw = np.radians(30.0)
    axis = np.array([np.cos(yaw), np.sin(yaw)])
    side = np.array([-np.sin(yaw), np.cos(yaw)])
    corners = [(-10, -4), (10, -4), (10, 4), (-10, 4)]
    ring = np.array([[100.0, 50.0] + a * axis + b * side for a, b in corners])
    plan = plan_building(ring, {"building": "apartments"}, 7, *NO_ROADS)
    assert plan is not None
    np.testing.assert_allclose(plan.center, [100.0, 50.0], atol=1e-6)
    assert np.isclose(np.cos(plan.yaw - yaw), 1.0) or np.isclose(
        np.cos(plan.yaw - yaw), -1.0
    )
    local = np.array(plan.payload.ring).reshape(-1, 2)
    assert _area(local) == pytest.approx(160.0, rel=1e-5)
    np.testing.assert_allclose(np.sort(np.abs(local[:, 0])), 10.0, atol=1e-4)
    np.testing.assert_allclose(np.abs(local[:, 1]), 4.0, atol=1e-4)
    assert plan.payload.front != NO_FRONT and plan.payload.front < len(local)

    data = Serialization.serialize(plan.payload)
    version, kind, levels, roof, front, seed, count = struct.unpack_from(
        "<iBBBBIi", data
    )
    assert (version, kind, front, seed) == (
        2,
        BuildingKind.APARTMENTS,
        plan.payload.front,
        building_seed(7),
    )
    assert 4 <= levels <= 6 and roof in (RoofKind.FLAT, RoofKind.HIPPED)
    assert count == 8
    # No lot: an empty list, then the fence styles and sides.
    offset = struct.calcsize("<iBBBBIi") + 4 * count
    assert struct.unpack_from("<iBBB", data, offset) == (0, 0, 0, 0)
    assert len(data) == offset + struct.calcsize("<iBBB")
    assert Serialization.schema(BUILDING_ARCHETYPE) is type(plan.payload)


def test_scattered_cottages_become_procedural_houses_facing_the_road():
    road = (np.array([[-50.0, -20.0]]), np.array([[50.0, -20.0]]))
    cottages = [
        PlacedMesh(
            label="simple_cottage",
            center=np.array([x, 0.0]),
            size_scale=1.2,
            yaw=0.3 * x,
        )
        for x in np.arange(-40.0, 40.0, 4.0)
    ]
    bench = PlacedMesh(
        label="wooden_bench", center=np.zeros(2), size_scale=1.0, yaw=0.0
    )
    grown = grow_scattered_houses([*cottages, bench], *road)
    assert grown[-1] is bench
    houses = grown[:-1]
    assert all(
        h.label == "building" and h.archetype == BUILDING_ARCHETYPE
        for h in houses
    )
    shapes = {len(h.payload.ring) // 2 for h in houses}
    assert shapes == {4, 6}
    for cottage, house in zip(cottages, houses):
        ring = house_ring(
            cottage.center,
            cottage.yaw,
            cottage.size_scale,
            house_seed(cottage.center),
        )
        # Inside the 12 m square times scale the stand-in reserved, turned by its yaw.
        c, s = np.cos(cottage.yaw), np.sin(cottage.yaw)
        unturned = (ring - cottage.center) @ np.array([[c, -s], [s, c]])
        assert np.abs(unturned).max() <= 6.0 * cottage.size_scale
        assert np.linalg.norm(house.center - cottage.center) < 2.0
        # The front edge's outward normal points at the road to the south.
        local = np.asarray(house.payload.ring).reshape(-1, 2)
        i = house.payload.front
        d = local[(i + 1) % len(local)] - local[i]
        c, s = np.cos(house.yaw), np.sin(house.yaw)
        out = np.array([d[1], -d[0]]) @ np.array([[c, s], [-s, c]])
        assert out[1] < 0.0


def test_degenerate_footprints_grow_nothing():
    assert (
        plan_building(
            np.array([[0, 0], [0.5, 0], [0.5, 0.5]]),
            {"building": "yes"},
            1,
            *NO_ROADS,
        )
        is None
    )

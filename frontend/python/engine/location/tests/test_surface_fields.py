"""Signed distance fields of water and roads, the layers painted from them and
the relief shaped by them."""

from types import SimpleNamespace

import numpy as np
import pytest
from engine.location.placement.ground_kernels import painted, relief_heights
from engine.location.placement.models import (
    LAYER_KIND_DIRT,
    LAYER_KIND_GRASS,
    LAYER_KIND_PAVEMENT,
    LAYER_KIND_SAND,
    LAYER_KIND_WATER,
    SemanticKind,
)
from engine.location.placement.noise import face_meters
from engine.location.placement.surface_fields import (
    SurfaceFields,
    encode_water,
    leaf_fields,
    water_depth,
)

LAYERS = 5


class FakeRegion:
    """A 40 m square lake at the origin, a road along y = 60 with a 4 m
    buffer, a track along y = -60 with a 3 m buffer, and a river along
    x = 100 with a 3 m buffer."""

    def __init__(self, clockwise: bool = False):
        ring = np.array(
            [[-20.0, -20.0], [20.0, -20.0], [20.0, 20.0], [-20.0, 20.0]]
        )
        self._ring = ring[::-1].copy() if clockwise else ring

    def line_segments(self, kind, keep=None):
        if kind == SemanticKind.ROAD:
            lines = [
                (
                    {"highway": "residential"},
                    [-200.0, 60.0],
                    [200.0, 60.0],
                    4.0,
                ),
                ({"highway": "track"}, [-200.0, -60.0], [200.0, -60.0], 3.0),
            ]
            kept = [
                (start, end, buffer)
                for tags, start, end, buffer in lines
                if keep is None
                or keep(SimpleNamespace(feature=SimpleNamespace(tags=tags)))
            ]
            starts, ends, buffers = (
                zip(*kept, strict=True) if kept else ((), (), ())
            )
            return (
                np.array(starts).reshape(-1, 2),
                np.array(ends).reshape(-1, 2),
                np.array(buffers),
            )
        if kind == SemanticKind.WATER:
            return (
                np.array([[100.0, -200.0]]),
                np.array([[100.0, 200.0]]),
                np.array([3.0]),
            )
        raise AssertionError(kind)

    def rings_for_kind(self, kind):
        assert kind == SemanticKind.WATER
        return [self._ring]


@pytest.mark.parametrize("clockwise", [False, True])
def test_water_is_signed_distance_to_the_shore_negative_inside(clockwise):
    fields = SurfaceFields(FakeRegion(clockwise), road_safety_margin=1.5)
    points = np.array(
        [
            [0.0, 0.0],
            [15.0, 0.0],
            [19.5, 0.0],
            [20.5, 0.0],
            [30.0, 0.0],
            [20.0, 25.0],
        ]
    )
    water = fields.water(points)
    np.testing.assert_allclose(
        water, [-20.0, -5.0, -0.5, 0.5, 10.0, 5.0], atol=1e-6
    )


def test_land_beyond_a_lakes_corner_is_dry_and_a_wide_lakes_middle_wet():
    fields = SurfaceFields(FakeRegion(), road_safety_margin=1.5)
    beyond = fields.water(np.array([[30.0, 30.0], [21.0, 20.0 + 30.0]]))
    np.testing.assert_allclose(
        beyond, [np.hypot(10.0, 10.0), np.hypot(30.0, 1.0)], atol=1e-6
    )
    wide = FakeRegion()
    wide._ring = wide._ring * 10.0
    middle = SurfaceFields(wide, road_safety_margin=1.5).water(
        np.array([[0.0, 0.0], [300.0, 0.0]])
    )
    assert middle[0] == -np.inf
    assert middle[1] > 50.0


def _leaf_cells(origin, resolution=256):
    u, v = np.meshgrid(
        np.arange(resolution), np.arange(resolution), indexing="xy"
    )
    return np.column_stack([u.ravel(), v.ravel()]) * 0.6 + origin


def test_a_leafs_fields_are_the_fields_at_its_cells():
    fields = SurfaceFields(FakeRegion(), road_safety_margin=1.5)
    # Over the lake's corner, the track, the road and the river.
    cells = _leaf_cells([-40.0, -70.0])
    leaf = fields.leaf(cells, 256)
    np.testing.assert_array_equal(leaf.water, fields.water(cells))
    np.testing.assert_array_equal(leaf.road, fields.road(cells))
    np.testing.assert_array_equal(leaf.trail, fields.trail(cells))
    np.testing.assert_array_equal(leaf.flow, fields.flow(cells))
    np.testing.assert_array_equal(leaf.embankment, 0.0)
    assert np.any(leaf.water < 0.0) and np.any(leaf.road < 0.0)


def test_leaves_baked_together_are_the_leaves_baked_alone():
    fields = SurfaceFields(FakeRegion(), road_safety_margin=1.5)
    cells = [_leaf_cells(o) for o in ([-40.0, -70.0], [60.0, -20.0])]
    together = leaf_fields([fields, fields], cells, 256)
    for leaf, alone in zip(together, cells, strict=True):
        single = fields.leaf(alone, 256)
        np.testing.assert_array_equal(leaf.water, single.water)
        np.testing.assert_array_equal(leaf.road, single.road)
        np.testing.assert_array_equal(leaf.flow, single.flow)


def test_waterways_and_roads_are_painted_at_their_buffer_less_the_safety_margin():
    fields = SurfaceFields(FakeRegion(), road_safety_margin=1.5)
    road = fields.road(np.array([[0.0, 60.0], [0.0, 65.0], [0.0, 160.0]]))
    np.testing.assert_allclose(road[:2], [-2.5, 2.5], atol=1e-6)
    assert np.isinf(road[2])
    river = fields.water(np.array([[100.0, 100.0], [104.0, 100.0]]))
    np.testing.assert_allclose(river, [-1.5, 2.5], atol=1e-6)


def test_earth_tracks_are_trails_painted_as_dirt_under_paved_roads():
    fields = SurfaceFields(FakeRegion(), road_safety_margin=1.5)
    points = np.array([[0.0, -60.0], [0.0, 60.0]])
    trail = fields.trail(points)
    road = fields.road(points)
    np.testing.assert_allclose(trail[0], -1.5, atol=1e-6)
    assert np.isinf(trail[1])
    assert np.isinf(road[0])
    weights = np.zeros((LAYERS, 2), np.uint8)
    weights[LAYER_KIND_GRASS] = 255
    (out,) = painted(
        [
            (
                weights,
                np.full(2, np.inf),
                np.array([np.inf, -3.0]),
                np.array([-3.0, -3.0]),
            )
        ]
    )
    assert out[LAYER_KIND_DIRT, 0] == 255
    assert out[LAYER_KIND_PAVEMENT, 1] == 255


def test_painted_layers_sum_to_255_and_follow_the_fields():
    cells = 6
    weights = np.zeros((LAYERS, cells), np.uint8)
    weights[LAYER_KIND_GRASS] = 255
    water = np.array([-5.0, 0.0, 1.0, 10.0, np.inf, np.inf], np.float32)
    road = np.array([np.inf, np.inf, np.inf, np.inf, -3.0, 10.0], np.float32)
    (out,) = painted([(weights, water, road, None)])
    assert out.dtype == np.uint8
    np.testing.assert_array_equal(out.astype(np.int32).sum(axis=0), 255)
    assert out[LAYER_KIND_WATER, 0] == 255
    assert 100 < out[LAYER_KIND_WATER, 1] < 155
    assert out[LAYER_KIND_SAND, 2] > 0
    assert out[LAYER_KIND_GRASS, 3] == 255
    assert out[LAYER_KIND_PAVEMENT, 4] == 255
    assert out[LAYER_KIND_GRASS, 5] == 255


def test_rivers_flow_downstream_fastest_mid_stream_and_lakes_are_still():
    fields = SurfaceFields(FakeRegion(), road_safety_margin=1.5)
    # The river runs from y = -200 to y = 200 along x = 100, 1.5 m wide.
    flow = fields.flow(
        np.array(
            [[100.0, 0.0], [101.0, 0.0], [103.0, 0.0], [0.0, 0.0], [50.0, 50.0]]
        )
    )
    np.testing.assert_allclose(flow[:, 0], 0.0, atol=1e-9)
    assert flow[0, 1] == pytest.approx(0.8)
    assert 0.0 < flow[1, 1] < flow[0, 1]
    np.testing.assert_allclose(flow[2:], 0.0)


def test_water_is_coded_as_flow_along_the_leaf_axes_then_depth():
    resolution, cell_m = 4, 0.5
    cells = resolution * resolution
    # A leaf whose u axis points north and v axis west, in a frame of meters.
    u, v = np.meshgrid(
        np.arange(resolution) + 0.5, np.arange(resolution) + 0.5, indexing="xy"
    )
    cell_en = np.column_stack([-v.ravel() * 0.6, u.ravel() * 0.6])
    north = np.tile([0.0, 1.2], (cells, 1))
    depth = np.full(cells, 2.0)
    coded = encode_water(north, depth, cell_en, resolution, cell_m)
    assert coded.shape == (3, cells)
    assert coded.dtype == np.uint8
    # 1.2 m/s north is 2 cells/s along u, 1 face meter/s, coded 128 + 127 / 2.
    np.testing.assert_array_equal(coded[0], 192)
    np.testing.assert_array_equal(coded[1], 128)
    # 2 m of the 4 m coded.
    np.testing.assert_array_equal(coded[2], 128)
    still = encode_water(
        np.zeros_like(north), depth, cell_en, resolution, cell_m
    )
    np.testing.assert_array_equal(still[:2], 128)
    dry = encode_water(
        np.zeros_like(north), np.zeros(cells), cell_en, resolution, cell_m
    )
    assert dry.shape == (0, 0)


def test_water_deepens_from_its_shore():
    depth = water_depth(np.array([np.inf, 1.0, 0.0, -2.0, -4.0, -50.0]))
    np.testing.assert_allclose(depth[[0, 1, 2]], 0.0)
    assert 0.0 < depth[3] < depth[4]
    np.testing.assert_allclose(depth[4:], 2.5)


def test_a_road_covers_half_a_cell_on_its_edge():
    weights = np.zeros((LAYERS, 3), np.uint8)
    weights[LAYER_KIND_GRASS] = 255
    road = np.array([-5.0, 0.0, 5.0])
    (out,) = painted([(weights, np.full(3, np.inf), road, None)])
    assert out[LAYER_KIND_PAVEMENT, 0] == 255
    assert out[LAYER_KIND_PAVEMENT, 1] in (127, 128)
    assert out[LAYER_KIND_PAVEMENT, 2] == 0


def _leaf_heights(fid, leaf_u, leaf_v, water=np.inf, road=np.inf):
    lod, power, radius = 18, 8, 6.371e6
    x, y = face_meters(leaf_u, leaf_v, lod, power, radius)
    full = np.full(x.shape, water, np.float64)
    roads = np.full(x.shape, road, np.float64)
    return (
        x,
        y,
        relief_heights([(x, y, fid, full, roads)])[0].reshape(
            1 << power, 1 << power
        ),
    )


def test_relief_meets_seamlessly_across_leaves():
    _, _, left = _leaf_heights(2, 1000, 2000)
    _, _, right = _leaf_heights(2, 1001, 2000)
    _, _, above = _leaf_heights(2, 1000, 2001)
    # Rows run v and columns u; neighbouring edge cells are one cell apart.
    assert np.max(np.abs(right[:, 0] - left[:, -1])) < 0.05
    assert np.max(np.abs(above[0, :] - left[-1, :])) < 0.05
    assert np.ptp(left) > 0.0


def test_relief_lies_level_at_shores_and_under_water():
    *_, shore = _leaf_heights(2, 1000, 2000, water=0.0)
    np.testing.assert_allclose(shore, 0.0, atol=1e-6)
    *_, under = _leaf_heights(2, 1000, 2000, water=-10.0)
    np.testing.assert_allclose(under, 0.0, atol=1e-6)


def test_no_land_lies_below_the_water():
    heights = []
    for leaf in range(1000, 1012):
        for water in (20.0, 46.0, np.inf):
            *_, land = _leaf_heights(2, leaf, 2000, water=water)
            assert land.min() >= 0.3 - 1e-5
            heights.append(land)
    # The hills still rise above their plains.
    assert max(h.max() for h in heights) > 2.0

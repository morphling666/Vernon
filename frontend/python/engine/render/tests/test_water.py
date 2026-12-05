"""The water shader's periods tile with the layer uv and the clock, and its
flow decoding matches the terrain patch's coding."""

import pytest
from engine.render.shader import geometry, water
from engine.render.shader.surface import SPACE_PERIOD, TIME_PERIOD

# terrain_patch.h's terrain_layer_period.
LAYER_PERIOD = 1024.0


def whole(value: float) -> bool:
    return value == pytest.approx(round(value))


def test_flow_phases_divide_the_clock():
    assert whole(TIME_PERIOD / water.FLOW_PERIOD_S)


@pytest.mark.parametrize("tile", [water.RIPPLE_TILE_M, water.FINE_TILE_M])
def test_ripple_tiles_divide_the_layer_and_world_periods(tile):
    assert whole(LAYER_PERIOD / tile)
    assert whole(SPACE_PERIOD / tile)


def test_fine_layer_pans_whole_tiles_per_clock_period():
    assert whole(water.FINE_DRIFT_X * TIME_PERIOD / water.FINE_TILE_M)
    assert whole(water.FINE_DRIFT_Y * TIME_PERIOD / water.FINE_TILE_M)


def test_flow_decodes_as_coded():
    # The device samples code / 255; still water is 128.
    def decode(code: int) -> float:
        return (code / 255.0 * 255.0 - 128.0) * (
            geometry.MAX_FLOW_SPEED / 127.0
        )

    assert decode(128) == pytest.approx(0.0)
    assert decode(255) == pytest.approx(geometry.MAX_FLOW_SPEED)
    assert decode(1) == pytest.approx(-geometry.MAX_FLOW_SPEED)


def test_water_decodes_with_the_bakes_coding():
    from engine.location.placement import surface_fields

    assert geometry.MAX_FLOW_SPEED == surface_fields._MAX_FLOW_SPEED_MPS
    assert geometry.MAX_WATER_DEPTH == surface_fields._MAX_WATER_DEPTH_M
    # The deepest baked water shades fully deep.
    assert water.DEEP_AT_M <= surface_fields._WATER_DEPTH_M

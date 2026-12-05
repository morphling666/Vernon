"""Water on the terrain: the water layer drawn as a level, glossy, flowing
surface, tinted by the depth the server bakes for it (the ground under water
lies at its surface, so it has no bed to show), with foam at the shore.

Ripples and the water layer's texture move by flow mapping (Vlachos, "Water
Flow in Portal 2", SIGGRAPH 2010): each is sampled twice, displaced along the
server's per-cell flow by two phases half a period apart, and cross-faded so
neither phase's jump back is seen. Still water drifts with the wind the same
way. A finer ripple layer pans across it, so the pattern never reads as one
repeating tile.
"""

from __future__ import annotations

import vernon_dsl as vd

from .common import xyz
from .surface import SurfaceContext, SurfaceInputs

# Seconds per flow phase; it divides TIME_PERIOD, so the clock's wrap is a
# phase's jump back like any other.
FLOW_PERIOD_S = 2.0
# Meters per repeat of the ripple normal map (scripts/make_water_normal.py)
# and of its finer layer; both divide the layer uv's 1024 m period.
RIPPLE_TILE_M = 4.0
FINE_TILE_M = 2.0
# The wind's drift of all water, in meters per second along the layer uv.
WIND_X = 0.07
WIND_Y = 0.03
# The fine layer pans at 80 and 120 tiles per TIME_PERIOD, so it is seamless
# where the clock wraps: (-80, 120) * FINE_TILE_M / TIME_PERIOD.
FINE_DRIFT_X = -0.0390625
FINE_DRIFT_Y = 0.05859375
RIPPLE_STRENGTH = 0.55
FINE_STRENGTH = 0.3

# The depth in meters the color reaches deep at, and the depth the shore's
# foam thins out over.
DEEP_AT_M = 2.5
FOAM_DEPTH_M = 0.35
WATER_ROUGHNESS = 0.16


@vd.func
def fraction(value: vd.f32) -> vd.f32:
    return value - vd.floor(value)


@vd.func
def flow_offset(
    flow: vd.Vector[vd.f32, 2], phase: vd.f32
) -> vd.Vector[vd.f32, 2]:
    """How far a phase has carried its sample along the flow, in meters."""
    return flow * (phase * FLOW_PERIOD_S)


@vd.func
def tile_slope(
    normals: vd.Texture["2d", vd.f32],  # noqa: F722
    sampler: vd.Sampler,
    uv: vd.Vector[vd.f32, 2],
    bias: vd.f32,
) -> vd.Vector[vd.f32, 2]:
    """The normal map's surface slope at `uv`, as -gradient of its height:
    slopes sum where normals would not."""
    n = xyz(vd.texture_sample_bias(normals, sampler, uv, bias)) * 2.0 - (
        vd.Vector([1.0, 1.0, 1.0])
    )
    return vd.Vector([n[0], n[1]]) / vd.max(n[2], 0.2)


@vd.func
def water_slope(
    context: SurfaceContext,
    normals: vd.Texture["2d", vd.f32],  # noqa: F722
    sampler: vd.Sampler,
    point: vd.Vector[vd.f32, 2],
    flow: vd.Vector[vd.f32, 2],
) -> vd.Vector[vd.f32, 2]:
    """The rippled surface's slope at layer uv `point`, in meters, along the
    layer uv's axes, for water moving at `flow` meters per second."""
    t = context.scene_seconds()
    drift = flow + vd.Vector([WIND_X, WIND_Y])
    first = fraction(t / FLOW_PERIOD_S)
    second = fraction(t / FLOW_PERIOD_S + 0.5)
    # Each phase weighs nothing when it jumps back.
    weight = 1.0 - vd.abs(1.0 - 2.0 * first)
    bias = context.texture_bias
    a = tile_slope(
        normals,
        sampler,
        (point - flow_offset(drift, first)) / RIPPLE_TILE_M,
        bias,
    )
    b = tile_slope(
        normals,
        sampler,
        (point - flow_offset(drift, second)) / RIPPLE_TILE_M
        + vd.Vector([0.5, 0.5]),
        bias,
    )
    # The fine layer is sampled a quarter turn around, (u, v) = (y, -x), so
    # its slope turns back by (-s_v, s_u).
    panned = point - vd.Vector([FINE_DRIFT_X, FINE_DRIFT_Y]) * t
    fine = tile_slope(
        normals,
        sampler,
        vd.Vector([panned[1], -panned[0]]) / FINE_TILE_M,
        bias,
    )
    return (a * weight + b * (1.0 - weight)) * RIPPLE_STRENGTH + vd.Vector(
        [-fine[1], fine[0]]
    ) * FINE_STRENGTH


@vd.func
def water_normal(
    inputs: SurfaceInputs, slope: vd.Vector[vd.f32, 2]
) -> vd.Vector[vd.f32, 3]:
    """The surface normal of `slope` around the terrain's frame, whose
    tangent and bitangent run along the layer uv."""
    n = vd.normalize(inputs.normal)
    t = vd.normalize(xyz(inputs.tangent) - n * vd.dot(n, xyz(inputs.tangent)))
    b = vd.cross(n, t) * inputs.tangent[3]
    return vd.normalize(t * slope[0] + b * slope[1] + n)


@vd.func
def water_color(
    context: SurfaceContext,
    layers: vd.Texture["2d_array", vd.f32],  # noqa: F722
    sampler: vd.Sampler,
    point: vd.Vector[vd.f32, 2],
    flow: vd.Vector[vd.f32, 2],
    tile_size: vd.f32,
    depth: vd.f32,
    slope: vd.Vector[vd.f32, 2],
) -> vd.Vector[vd.f32, 3]:
    """The water layer's texture carried by the flow in the shallows, a blue
    channel in the deep, and foam at the shore broken by the ripples."""
    t = context.scene_seconds()
    drift = flow + vd.Vector([WIND_X, WIND_Y])
    first = fraction(t / FLOW_PERIOD_S)
    second = fraction(t / FLOW_PERIOD_S + 0.5)
    weight = 1.0 - vd.abs(1.0 - 2.0 * first)
    uv_a = (point - flow_offset(drift, first)) / tile_size
    uv_b = (point - flow_offset(drift, second)) / tile_size + vd.Vector(
        [0.5, 0.5]
    )
    bias = context.texture_bias
    shallow = xyz(
        vd.texture_sample_bias(
            layers, sampler, vd.Vector([uv_a[0], uv_a[1], 4.0]), bias
        )
    ) * weight + xyz(
        vd.texture_sample_bias(
            layers, sampler, vd.Vector([uv_b[0], uv_b[1], 4.0]), bias
        )
    ) * (1.0 - weight)
    deep = vd.clamp(depth / DEEP_AT_M, 0.0, 1.0)
    deep = deep * deep * (3.0 - 2.0 * deep)
    color = shallow * 0.9 * (1.0 - deep) + vd.Vector([0.02, 0.17, 0.30]) * deep
    shore = vd.clamp(1.0 - depth / FOAM_DEPTH_M, 0.0, 1.0)
    lace = vd.clamp(vd.sqrt(vd.dot(slope, slope)) * 1.6, 0.0, 1.0)
    foam = vd.clamp(shore * (0.35 + 0.9 * lace), 0.0, 1.0)
    return color * (1.0 - foam) + vd.Vector([0.88, 0.94, 0.94]) * foam

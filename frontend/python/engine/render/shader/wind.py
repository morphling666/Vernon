"""Procedural wind for plants, after Crysis's vegetation bending (Sousa,
"Vegetation Procedural Animation and Shading in Crysis", GPU Gems 3, ch. 16):
a main bend leaning the whole plant along the wind, quadratic in height and
length-preserving about the pivot, plus a detail flutter along the normal.

The wind is the material's parameters, not a scene global, so a site's
materials (or instances derived from them) set their own. Plants need no
vertex data for it: the kit puts every asset's pivot on the ground with its
mesh +Y up, so the bend weight is the height above the pivot.
"""

from __future__ import annotations

import vernon_dsl as vd

from .surface import VertexContext, VertexInputs

TAU = 6.283185307179586
# Heights above bend_height bend as if at MAX_BEND * bend_height, which caps
# the lean at MAX_BEND^2 times the bend at bend_height: a material's
# max_vertex_offset must cover strength * (1 + gust) * MAX_BEND^2 + flutter.
MAX_BEND = 1.5


@vd.struct(shared=True)
class Wind:
    # World direction the wind blows toward; only its part along the plant's
    # ground plane bends it, so one direction serves a whole planet's site.
    direction: vd.Vector[vd.f32, 3]
    # Meters the plant leans at bend_height in steady wind.
    strength: vd.f32
    # The height in meters at which the lean reaches strength.
    bend_height: vd.f32
    # The fraction of strength the gusts add at their peak.
    gust: vd.f32
    # Gusts per second; a whole multiple of 1 / TIME_PERIOD never jumps when
    # the clock wraps (surface.py).
    gust_frequency: vd.f32
    # Meters between gust fronts, which travel along the wind; a divisor of
    # SPACE_PERIOD keeps them continuous where positions wrap.
    gust_length: vd.f32
    # Meters the surface flutters along its normal at bend_height; 0 for
    # bark and stems.
    flutter: vd.f32
    flutter_frequency: vd.f32


@vd.struct(shared=True)
class DistanceFade:
    # Meters from the camera at which a plant starts shrinking toward its
    # pivot and at which it has vanished, so scattered ground cover ends in
    # a soft edge rather than at its chunks' squares. Plants seen from any
    # distance (trees) set both beyond the farthest view.
    start: vd.f32
    end: vd.f32


@vd.func
def fade(
    distance_fade: DistanceFade, vertex: VertexInputs, context: VertexContext
) -> VertexInputs:
    span = vd.max(distance_fade.end - distance_fade.start, 1e-3)
    scale = vd.clamp(
        (distance_fade.end - context.camera_distance()) / span, 0.0, 1.0
    )
    return VertexInputs(
        vertex.position * scale,
        vertex.normal,
        vertex.tangent,
        vertex.uv,
        vertex.color,
    )


@vd.func
def sway(
    wind: Wind, vertex: VertexInputs, context: VertexContext
) -> VertexInputs:
    up_axis = context.local_to_world(vd.Vector([0.0, 1.0, 0.0]))
    up_scale = vd.max(vd.norm(up_axis), 1e-6)
    up = up_axis * (1.0 / up_scale)
    height = vd.max(vertex.position[1], 0.0) * up_scale
    bend = vd.min(height / wind.bend_height, MAX_BEND)

    seconds = context.scene_seconds()
    front = vd.dot(context.object_position(), wind.direction) / wind.gust_length
    gust = 0.5 + 0.5 * vd.sin(TAU * (wind.gust_frequency * seconds - front))
    lean = wind.direction - up * vd.dot(wind.direction, up)
    offset = lean * (wind.strength * (1.0 + wind.gust * gust) * bend * bend)

    world_point = context.world_position(vertex.position)
    flutter_phase = vd.dot(world_point, vd.Vector([2.9, 3.7, 3.1]))
    flutter = (
        wind.flutter
        * vd.min(bend, 1.0)
        * vd.sin(TAU * wind.flutter_frequency * seconds + flutter_phase)
    )
    normal = vd.normalize(context.local_to_world(vertex.normal))
    offset = offset + normal * flutter

    # Rescaling to the original distance from the pivot turns the lean into a
    # rotation, so tall plants dip as they bend instead of stretching.
    moved = vertex.position + context.world_to_local(offset)
    reach = vd.norm(vertex.position)
    position = moved * (reach / vd.max(vd.norm(moved), 1e-6))
    return VertexInputs(
        position, vertex.normal, vertex.tangent, vertex.uv, vertex.color
    )

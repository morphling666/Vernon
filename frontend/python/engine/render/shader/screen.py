"""Fullscreen passes: the covering triangle and view rays from the depth
buffer."""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .common import xyz


@vd.struct(shared=True)
class ScreenRays:
    # Map from (NDC x, NDC y, stored depth, 1) to camera-relative world space
    # in meters: the inverse view-projection of the camera's rotation, times
    # the backend's stored-depth-to-NDC remap.
    screen_to_world: vd.Matrix[vd.f32, 4, 4]


@vd.struct
class ScreenVaryings:
    position: Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]
    ndc: vd.Vector[vd.f32, 2]


@vd.func
def fullscreen_corner(vertex_index: vd.u32) -> vd.Vector[vd.f32, 2]:
    # One triangle covering clip space: (-1, -1), (3, -1), (-1, 3).
    x = 3.0 if vertex_index == 1 else -1.0
    y = 3.0 if vertex_index == 2 else -1.0
    return vd.Vector([x, y])


# Composites an overlay's color over the display target by the overlay's
# alpha and keeps the display's alpha.
OVERLAY_BLENDS = {
    0: vd.ColorBlendState(
        enabled=True,
        source_color=vd.BlendFactor.SOURCE_ALPHA,
        destination_color=vd.BlendFactor.ONE_MINUS_SOURCE_ALPHA,
        source_alpha=vd.BlendFactor.ZERO,
        destination_alpha=vd.BlendFactor.ONE,
    ),
}
OVERLAY_TARGETS = vd.target_formats(colors={0: vd.rgba8_unorm})


@vd.func
def frame_texel(
    coordinate: vd.Vector[vd.f32, 4],
    resolution: vd.Vector[vd.f32, 2],
    size: vd.Vector[vd.u32, 2],
) -> vd.Vector[vd.i32, 2]:
    # The texel of a frame texture of `size` under the fragment at
    # `coordinate`, for passes drawing into the display target, which may have
    # another extent than the frame.
    x = coordinate[0] / resolution[0] * vd.f32(size[0])
    y = coordinate[1] / resolution[1] * vd.f32(size[1])
    return vd.Vector([vd.i32(x), vd.i32(y)])


@vd.vertex
def screen_vertex(
    vertex_index: Annotated[vd.u32, vd.builtin("vertex_index")],
) -> ScreenVaryings:
    corner = fullscreen_corner(vertex_index)
    return ScreenVaryings(vd.Vector([corner, 0.0, 1.0]), corner)


@vd.vertex
def fullscreen_vertex(
    vertex_index: Annotated[vd.u32, vd.builtin("vertex_index")],
) -> Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]:
    return vd.Vector([fullscreen_corner(vertex_index), 0.0, 1.0])


@vd.func
def screen_point(
    rays: ScreenRays, ndc: vd.Vector[vd.f32, 2], depth: vd.f32
) -> vd.Vector[vd.f32, 3]:
    point = vd.matmul(rays.screen_to_world, vd.Vector([ndc, depth, 1.0]))
    return xyz(point) / point[3]


@vd.func
def view_ray(
    rays: ScreenRays, ndc: vd.Vector[vd.f32, 2]
) -> vd.Vector[vd.f32, 3]:
    # Near to far rather than origin to far, so orthographic views work too.
    return vd.normalize(
        screen_point(rays, ndc, 1.0) - screen_point(rays, ndc, 0.0)
    )

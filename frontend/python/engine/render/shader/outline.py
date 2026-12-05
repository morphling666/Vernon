"""Selection outline: drawn over the display image in the editor overlay.

A pixel outside the selection is outlined when a selected pixel of the ID
target lies within the outline width, so the outline hugs the visible part of
each selected proxy and never covers it.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .common import xyz
from .screen import (
    OVERLAY_BLENDS,
    OVERLAY_TARGETS,
    frame_texel,
    fullscreen_vertex,
)

# The ID target's selection bit, selected_object_bit in frame_feature.h.
SELECTED = 0x80000000


@vd.struct(shared=True)
class OutlineConstants:
    # Display-encoded, composited over the display image by its alpha.
    color: vd.Vector[vd.f32, 4]
    # In texels of the ID target.
    width: vd.u32


@vd.func
def selected_at(
    object_ids: vd.Texture["2d", vd.u32],  # noqa: F722
    x: vd.i32,
    y: vd.i32,
) -> vd.u32:
    identifier = vd.texture_load(object_ids, vd.Vector([x, y]))[0]
    return vd.u32(1) if identifier >= vd.u32(SELECTED) else vd.u32(0)


@vd.fragment
def outline_fragment(
    outline: Annotated[OutlineConstants, vd.uniform()],
    object_ids: vd.Texture["2d", vd.u32],  # noqa: F722
) -> vd.Vector[vd.f32, 4]:
    size = vd.texture_size(object_ids)
    columns = vd.i32(size[0])
    rows = vd.i32(size[1])
    texel = frame_texel(vd.fragment_coord(), vd.resolution(), size)
    x = texel[0]
    y = texel[1]
    radius = vd.i32(outline.width)
    coverage = 0.0
    if selected_at(object_ids, x, y) == vd.u32(0):
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                column = x + dx
                row = y + dy
                if (
                    dx * dx + dy * dy <= radius * radius
                    and column >= 0
                    and column < columns
                    and row >= 0
                    and row < rows
                ):
                    if selected_at(object_ids, column, row) != vd.u32(0):
                        coverage = 1.0
    return vd.Vector([xyz(outline.color), outline.color[3] * coverage])


outline_asset = vd.program_asset(
    id="pipelines/editor/outline",
    program=vd.pipeline(
        fullscreen_vertex,
        outline_fragment,
        state=vd.graphics_state(color_blends=OVERLAY_BLENDS),
        targets=OVERLAY_TARGETS,
    ),
    variants=({},),
)

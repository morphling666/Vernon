"""Debug lines: drawn over the display image in the editor overlay.

Lines that test the scene depth compare their own depth with the scene's in
the fragment, because the display target may have another extent than the
scene depth and so cannot share a depth attachment with it.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .screen import OVERLAY_BLENDS, OVERLAY_TARGETS, frame_texel

# Floats per vertex in DebugLines.vertices; debug_draw.cpp's vertex_floats.
VERTEX_FLOATS = 8


@vd.struct(shared=True)
class DebugView:
    # View rotation times projection; the camera sits at the origin.
    view_projection: vd.Matrix[vd.f32, 4, 4]


@vd.binding_group
class DebugLines:
    # Two vertices per line, each the camera-relative position in meters
    # (xyz), 1 to test the scene depth or 0 to draw over it, and the
    # display-encoded RGBA color.
    vertices: vd.TensorView[vd.f32, (vd.dyn, VERTEX_FLOATS), vd.read]


@vd.struct
class DebugVaryings:
    position: Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]
    color: vd.Vector[vd.f32, 4]
    tested: vd.u32


@vd.vertex
def debug_line_vertex(
    lines: DebugLines,
    view: Annotated[DebugView, vd.uniform()],
    vertex_index: Annotated[vd.u32, vd.builtin("vertex_index")],
) -> DebugVaryings:
    v = lines.vertices
    i = vertex_index
    position = vd.Vector([v[i, 0], v[i, 1], v[i, 2], 1.0])
    return DebugVaryings(
        vd.matmul(view.view_projection, position),
        vd.Vector([v[i, 4], v[i, 5], v[i, 6], v[i, 7]]),
        vd.u32(1) if v[i, 3] > 0.5 else vd.u32(0),
    )


@vd.fragment
def debug_line_fragment(
    color: Annotated[vd.Vector[vd.f32, 4], vd.varying()],
    tested: Annotated[vd.u32, vd.varying()],
    scene_depth: vd.Texture["2d", vd.f32],  # noqa: F722
) -> vd.Vector[vd.f32, 4]:
    coordinate = vd.fragment_coord()
    if tested != vd.u32(0):
        texel = frame_texel(
            coordinate, vd.resolution(), vd.texture_size(scene_depth)
        )
        if coordinate[2] > vd.texture_load(scene_depth, texel)[0]:
            vd.discard_fragment()
    return color


debug_lines_asset = vd.program_asset(
    id="pipelines/editor/debug_lines",
    program=vd.pipeline(
        debug_line_vertex,
        debug_line_fragment,
        state=vd.graphics_state(topology=vd.lines, color_blends=OVERLAY_BLENDS),
        targets=OVERLAY_TARGETS,
    ),
    variants=({},),
)

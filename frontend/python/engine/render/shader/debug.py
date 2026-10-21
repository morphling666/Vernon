"""Debug lines: drawn over the display image in the editor overlay.

Lines that test the scene depth compare their own depth with the scene's in
the fragment, because the display target may have another extent than the
scene depth and so cannot share a depth attachment with it.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .screen import OVERLAY_BLENDS, OVERLAY_TARGETS, frame_texel


@vd.struct(shared=True)
class DebugView:
    # View rotation times projection; the camera sits at the origin.
    view_projection: vd.Matrix[vd.f32, 4, 4]


@vd.binding_group
class DebugLines:
    # Two vertices per line.
    # Camera-relative position in meters.
    position: Annotated[vd.Vector[vd.f32, 3], vd.attribute()]
    # 1 to test the scene depth, 0 to draw over it.
    tested: Annotated[vd.f32, vd.attribute()]
    # Display-encoded RGBA.
    color: Annotated[vd.Vector[vd.f32, 4], vd.attribute()]


@vd.struct
class DebugVaryings:
    position: Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]
    color: vd.Vector[vd.f32, 4]
    tested: vd.u32


@vd.vertex
def debug_line_vertex(
    lines: DebugLines,
    view: Annotated[DebugView, vd.uniform()],
) -> DebugVaryings:
    p = lines.position
    return DebugVaryings(
        vd.matmul(view.view_projection, vd.Vector([p[0], p[1], p[2], 1.0])),
        lines.color,
        vd.u32(1) if lines.tested > 0.5 else vd.u32(0),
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

"""Dear ImGui: draws ImGui's draw lists into a window surface.

ImGui's vertex colors and the textures it shows are display-encoded, and the
window surface is rgba8_unorm, so values pass through without encoding.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

# Floats per vertex in UiGeometry.vertices; ui_renderer.cpp's vertex_floats.
VERTEX_FLOATS = 8


@vd.struct(shared=True)
class UiProjection:
    # Clip-space position = display position * scale + translate.
    scale: vd.Vector[vd.f32, 2]
    translate: vd.Vector[vd.f32, 2]


@vd.binding_group
class UiGeometry:
    # Per vertex: the position in display pixels (xy), the UV (xy) and the
    # RGBA color over 255.
    vertices: vd.TensorView[vd.f32, (vd.dyn, VERTEX_FLOATS), vd.read]


@vd.binding_group
class UiTexture:
    image: vd.Texture["2d", vd.f32]  # noqa: F722
    sampler: vd.Sampler


@vd.struct
class UiVaryings:
    position: Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]
    uv: vd.Vector[vd.f32, 2]
    color: vd.Vector[vd.f32, 4]


@vd.vertex
def imgui_vertex(
    geometry: UiGeometry,
    projection: Annotated[UiProjection, vd.uniform()],
    vertex_index: Annotated[vd.u32, vd.builtin("vertex_index")],
) -> UiVaryings:
    v = geometry.vertices
    i = vertex_index
    position = vd.Vector([v[i, 0], v[i, 1]]) * projection.scale
    clip = position + projection.translate
    return UiVaryings(
        vd.Vector([clip, 0.0, 1.0]),
        vd.Vector([v[i, 2], v[i, 3]]),
        vd.Vector([v[i, 4], v[i, 5], v[i, 6], v[i, 7]]),
    )


@vd.fragment
def imgui_fragment(
    texture: UiTexture,
    uv: Annotated[vd.Vector[vd.f32, 2], vd.varying()],
    color: Annotated[vd.Vector[vd.f32, 4], vd.varying()],
) -> vd.Vector[vd.f32, 4]:
    return color * vd.texture_sample(texture.image, texture.sampler, uv)


# The blending ImGui's reference renderers use: source alpha over, and alpha
# accumulates coverage.
UI_BLENDS = {
    0: vd.ColorBlendState(
        enabled=True,
        source_color=vd.BlendFactor.SOURCE_ALPHA,
        destination_color=vd.BlendFactor.ONE_MINUS_SOURCE_ALPHA,
        source_alpha=vd.BlendFactor.ONE,
        destination_alpha=vd.BlendFactor.ONE_MINUS_SOURCE_ALPHA,
    ),
}

imgui_asset = vd.program_asset(
    id="pipelines/editor/imgui",
    program=vd.pipeline(
        imgui_vertex,
        imgui_fragment,
        state=vd.graphics_state(color_blends=UI_BLENDS),
        targets=vd.target_formats(colors={0: vd.rgba8_unorm}),
    ),
    variants=({},),
)

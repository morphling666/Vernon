"""Context templates: pipelines specialized by a surface type (MATERIAL) and
a geometry kind (GEOMETRY).

A surface type provides `surface(SurfaceInputs)` returning a shading model
with `shade(Lighting, view_direction)`. A geometry kind provides
`fetch(vertex_index) -> VertexInputs`.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated

import vernon_dsl as vd

from .surface import Lighting, SurfaceInputs

MATERIAL = vd.specialization("MATERIAL", vd.type)
GEOMETRY = vd.specialization("GEOMETRY", vd.type)


@vd.struct(shared=True)
class DrawConstants:
    # View rotation times projection; the camera sits at the origin.
    view_projection: vd.Matrix[vd.f32, 4, 4]
    # Model matrix with the camera position subtracted, computed in f64.
    model: vd.Matrix[vd.f32, 4, 4]
    # Inverse transpose of the model's upper 3x3, padded to 4x4.
    normal_matrix: vd.Matrix[vd.f32, 4, 4]


@vd.struct
class SurfaceVaryings:
    position: Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]
    view_position: vd.Vector[vd.f32, 3]
    normal: vd.Vector[vd.f32, 3]
    uv: vd.Vector[vd.f32, 2]


@vd.vertex
def surface_vertex(
    geometry: GEOMETRY,
    draw: Annotated[DrawConstants, vd.uniform()],
    vertex_index: Annotated[vd.u32, vd.builtin("vertex_index")],
) -> SurfaceVaryings:
    vertex = geometry.fetch(vertex_index)
    view = vd.matmul(draw.model, vd.Vector([vertex.position, 1.0]))
    normal = vd.matmul(draw.normal_matrix, vd.Vector([vertex.normal, 0.0]))
    return SurfaceVaryings(
        vd.matmul(draw.view_projection, view),
        vd.Vector([view[0], view[1], view[2]]),
        vd.Vector([normal[0], normal[1], normal[2]]),
        vertex.uv,
    )


@vd.fragment
def surface_fragment(
    view_position: Annotated[vd.Vector[vd.f32, 3], vd.varying()],
    normal: Annotated[vd.Vector[vd.f32, 3], vd.varying()],
    uv: Annotated[vd.Vector[vd.f32, 2], vd.varying()],
    material: MATERIAL,
    lighting: Annotated[Lighting, vd.uniform()],
) -> vd.Vector[vd.f32, 4]:
    surface = material.surface(
        SurfaceInputs(view_position, vd.normalize(normal), uv)
    )
    return surface.shade(lighting, vd.normalize(view_position * -1.0))


@vd.vertex
def depth_vertex(
    geometry: GEOMETRY,
    draw: Annotated[DrawConstants, vd.uniform()],
    vertex_index: Annotated[vd.u32, vd.builtin("vertex_index")],
) -> Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]:
    # Must match surface_vertex's position expression exactly: forward tests
    # depth EQUAL against this prepass.
    vertex = geometry.fetch(vertex_index)
    view = vd.matmul(draw.model, vd.Vector([vertex.position, 1.0]))
    return vd.matmul(draw.view_projection, view)


@vd.fragment
def depth_fragment() -> None:
    return


COLOR_TARGETS = vd.target_formats(
    colors={0: vd.rgba16_float}, depth=vd.d32_float
)
DEPTH_TARGETS = vd.target_formats(depth=vd.d32_float)
CULL_BACK = vd.RasterizationState(cull_mode=vd.CullMode.BACK)
TEST_ONLY = vd.DepthStencilState(
    depth_test=True,
    depth_write=False,
    depth_compare=vd.CompareOperation.LESS_EQUAL,
)


def _blend(
    source: vd.BlendFactor, destination: vd.BlendFactor
) -> vd.ColorBlendState:
    return vd.ColorBlendState(
        enabled=True,
        source_color=source,
        destination_color=destination,
        source_alpha=vd.BlendFactor.ONE,
        destination_alpha=vd.BlendFactor.ONE_MINUS_SOURCE_ALPHA,
    )


forward = vd.pipeline(
    surface_vertex,
    surface_fragment,
    state=vd.graphics_state(
        rasterization=CULL_BACK,
        depth_stencil=vd.DepthStencilState(
            depth_test=True,
            depth_write=False,
            depth_compare=vd.CompareOperation.EQUAL,
        ),
    ),
    targets=COLOR_TARGETS,
)

translucent = vd.pipeline(
    surface_vertex,
    surface_fragment,
    state=vd.graphics_state(
        rasterization=CULL_BACK,
        depth_stencil=TEST_ONLY,
        color_blends={
            0: _blend(
                vd.BlendFactor.SOURCE_ALPHA,
                vd.BlendFactor.ONE_MINUS_SOURCE_ALPHA,
            )
        },
    ),
    targets=COLOR_TARGETS,
)

additive = vd.pipeline(
    surface_vertex,
    surface_fragment,
    state=vd.graphics_state(
        rasterization=CULL_BACK,
        depth_stencil=TEST_ONLY,
        color_blends={
            0: _blend(vd.BlendFactor.SOURCE_ALPHA, vd.BlendFactor.ONE)
        },
    ),
    targets=COLOR_TARGETS,
)

depth = vd.pipeline(
    depth_vertex,
    depth_fragment,
    state=vd.graphics_state(
        rasterization=CULL_BACK,
        depth_stencil=vd.DepthStencilState(
            depth_test=True,
            depth_write=True,
            depth_compare=vd.CompareOperation.LESS,
        ),
    ),
    targets=DEPTH_TARGETS,
)


@dataclass(frozen=True)
class Context:
    name: str
    program: vd.Pipeline
    # False for contexts keyed by geometry kind only.
    reads_surface: bool


CONTEXTS = {
    context.name: context
    for context in (
        Context("forward", forward, True),
        Context("translucent", translucent, True),
        Context("additive", additive, True),
        Context("depth", depth, False),
    )
}

# pyright: reportMissingImports=false, reportUndefinedVariable=false
# ruff: noqa: F821

from typing import Annotated

import vernon_dsl as vd


@vd.struct
class CubeMapVertexOutput:
    position: Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]
    tex_coord: vd.Vector[vd.f32, 3]


@vd.vertex
def cube_map_vertex(
    aPos: Annotated[vd.Vector[vd.f32, 3], vd.attribute()],
    projection: Annotated[vd.Matrix[vd.f32, 4, 4], vd.uniform()],
    view: Annotated[vd.Matrix[vd.f32, 4, 4], vd.uniform()],
    model: Annotated[vd.Matrix[vd.f32, 4, 4], vd.uniform()],
) -> CubeMapVertexOutput:
    position = vd.matmul(
        projection,
        vd.matmul(view, vd.matmul(model, vd.Vector([aPos, 1.0]))),
    )
    return CubeMapVertexOutput(
        vd.Vector([position.x, position.y, position.w, position.w]),
        aPos,
    )


@vd.fragment
def cube_map_fragment(
    tex_coord: Annotated[
        vd.Vector[vd.f32, 3],
        vd.varying(),
    ],
    cubeMap: Annotated[
        vd.Texture["cube", vd.f32],
        vd.resource(set=0, binding=0),
    ],
) -> vd.Vector[vd.f32, 4]:
    return vd.texture_sample(cubeMap, tex_coord)


cube_map_asset = vd.program_asset(
    id="pipelines/cube_map",
    program=vd.pipeline(
        cube_map_vertex,
        cube_map_fragment,
        targets=vd.target_formats(colors={0: vd.rgba16_float}),
    ),
    variants=({},),
)

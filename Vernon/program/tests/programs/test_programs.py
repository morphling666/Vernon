"""DSL sources of the Program assets the engine Program tests cook at build time."""

from typing import Annotated

import vernon_dsl as vd


@vd.kernel(workgroup_size=(1, 1, 1))
def scale_values(
    values: vd.TensorView[vd.f32, (vd.dyn,), vd.read_write],
    factor: vd.f32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    index = gid[0]
    values[index] = values[index] * factor


@vd.kernel(workgroup_size=(1, 1, 1))
def square_value(
    source: vd.TensorView[vd.f32, (1,), vd.read],
    output: vd.TensorView[vd.f32, (1,), vd.write],
) -> None:
    output[0] = source[0] * source[0]


class Square(vd.Module):
    def forward(
        self,
        source: vd.TensorView[vd.f32, (1,), vd.read],
    ) -> vd.TensorStorage:
        output = vd.empty_like(source)
        square_value(source, output, grid=(1, 1, 1))
        return output


OPERATOR = vd.specialization("OPERATOR", vd.type)


@vd.struct(shared=True)
class Affine:
    scale: vd.f32
    offset: vd.f32


@vd.binding_group
class Scaled:
    affine: Affine

    @vd.func
    def apply(self, x: vd.f32) -> vd.f32:
        return x * self.affine.scale + self.affine.offset


@vd.binding_group
class Clamped:
    limit: vd.f32

    @vd.func
    def apply(self, x: vd.f32) -> vd.f32:
        return vd.min(x, self.limit)


@vd.kernel(workgroup_size=(1, 1, 1))
def apply_operator(
    values: vd.TensorView[vd.f32, (vd.dyn,), vd.read_write],
    operator: OPERATOR,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    index = gid[0]
    values[index] = operator.apply(values[index])


@vd.vertex
def triangle_vertex(
    position: Annotated[vd.Vector[vd.f32, 2], vd.attribute()],
) -> Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]:
    return vd.Vector([position, 0.0, 1.0])


@vd.fragment
def solid_fragment() -> vd.Vector[vd.f32, 4]:
    return vd.Vector([1.0, 0.25, 0.0, 1.0])


@vd.fragment
def tinted_fragment(
    tint: Annotated[vd.Vector[vd.f32, 4], vd.uniform()],
) -> vd.Vector[vd.f32, 4]:
    return tint


_color_target = vd.target_formats(colors={0: vd.rgba8_unorm})

scale = vd.program_asset(id="tests/scale", program=scale_values)

operators = vd.program_asset(
    id="tests/operators",
    program=apply_operator,
    variants=({OPERATOR: Scaled}, {OPERATOR: Clamped}),
)

square = vd.program_asset(
    id="tests/square",
    program=vd.ad.vjp(Square(), wrt=("source",), outputs=("output",)),
)

triangle = vd.program_asset(
    id="tests/triangle",
    program=vd.pipeline(triangle_vertex, solid_fragment, targets=_color_target),
)

recorded_opaque = vd.program_asset(
    id="tests/recorded_opaque",
    program=vd.pipeline(
        triangle_vertex, tinted_fragment, targets=_color_target
    ),
)

recorded_blended = vd.program_asset(
    id="tests/recorded_blended",
    program=vd.pipeline(
        triangle_vertex,
        tinted_fragment,
        state=vd.graphics_state(
            color_blends={
                0: vd.ColorBlendState(
                    enabled=True,
                    source_color=vd.BlendFactor.SOURCE_ALPHA,
                    destination_color=vd.BlendFactor.ONE_MINUS_SOURCE_ALPHA,
                    source_alpha=vd.BlendFactor.ONE,
                    destination_alpha=vd.BlendFactor.ONE_MINUS_SOURCE_ALPHA,
                )
            }
        ),
        targets=_color_target,
    ),
)

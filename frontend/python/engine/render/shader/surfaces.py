"""Library surface types: binding groups that turn parameters into a shading
model's surface output."""

from __future__ import annotations

import vernon_dsl as vd

from .common import xyz
from .shading import DefaultLit, Unlit
from .surface import SurfaceInputs


@vd.struct(shared=True)
class DefaultLitParams:
    base_color: vd.Vector[vd.f32, 4]
    metallic: vd.f32
    roughness: vd.f32


@vd.binding_group
class DefaultLitSurface:
    params: DefaultLitParams
    base_color_map: vd.Texture["2d", vd.f32]  # noqa: F722
    base_color_sampler: vd.Sampler

    @vd.func
    def surface(self, inputs: SurfaceInputs) -> DefaultLit:
        texel = vd.texture_sample(
            self.base_color_map, self.base_color_sampler, inputs.uv
        )
        tint = texel * self.params.base_color
        return DefaultLit(
            xyz(tint),
            vd.clamp(self.params.metallic, 0.0, 1.0),
            vd.clamp(self.params.roughness, 0.0, 1.0),
            vd.normalize(inputs.normal),
            tint[3],
        )


@vd.struct(shared=True)
class UnlitParams:
    color: vd.Vector[vd.f32, 4]


@vd.binding_group
class UnlitSurface:
    params: UnlitParams
    color_map: vd.Texture["2d", vd.f32]  # noqa: F722
    color_sampler: vd.Sampler

    @vd.func
    def surface(self, inputs: SurfaceInputs) -> Unlit:
        texel = vd.texture_sample(self.color_map, self.color_sampler, inputs.uv)
        tint = texel * self.params.color
        return Unlit(xyz(tint), tint[3])

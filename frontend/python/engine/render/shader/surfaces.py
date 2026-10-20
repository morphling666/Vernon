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
    # Emitted radiance, multiplied by the emissive map.
    emissive: vd.Vector[vd.f32, 3]
    metallic: vd.f32
    roughness: vd.f32
    # Scales the normal map's tangent-plane offset; 0 ignores the map.
    normal_scale: vd.f32
    # How much of the occlusion map applies; 0 ignores the map.
    occlusion_strength: vd.f32


@vd.func
def mapped_normal(
    inputs: SurfaceInputs, texel: vd.Vector[vd.f32, 4], scale: vd.f32
) -> vd.Vector[vd.f32, 3]:
    # The interpolated frame is re-orthogonalized per pixel, the convention
    # of tangents generated per vertex (geometry_table.h).
    n = vd.normalize(inputs.normal)
    t = vd.normalize(xyz(inputs.tangent) - n * vd.dot(n, xyz(inputs.tangent)))
    b = vd.cross(n, t) * inputs.tangent[3]
    offset = xyz(texel) * 2.0 - vd.Vector([1.0, 1.0, 1.0])
    return vd.normalize(
        t * (offset[0] * scale) + b * (offset[1] * scale) + n * offset[2]
    )


@vd.binding_group
class DefaultLitSurface:
    # The maps follow glTF 2.0's metallic-roughness model: roughness in the
    # metallic-roughness map's green channel, metalness in its blue channel,
    # occlusion in the occlusion map's red channel, and a tangent-space
    # normal map.
    params: DefaultLitParams
    base_color_map: vd.Texture["2d", vd.f32]  # noqa: F722
    base_color_sampler: vd.Sampler
    metallic_roughness_map: vd.Texture["2d", vd.f32]  # noqa: F722
    metallic_roughness_sampler: vd.Sampler
    normal_map: vd.Texture["2d", vd.f32]  # noqa: F722
    normal_sampler: vd.Sampler
    occlusion_map: vd.Texture["2d", vd.f32]  # noqa: F722
    occlusion_sampler: vd.Sampler
    emissive_map: vd.Texture["2d", vd.f32]  # noqa: F722
    emissive_sampler: vd.Sampler

    @vd.func
    def surface(self, inputs: SurfaceInputs) -> DefaultLit:
        uv = inputs.uv
        params = self.params
        tint = (
            vd.texture_sample(self.base_color_map, self.base_color_sampler, uv)
            * params.base_color
        )
        metallic_roughness = vd.texture_sample(
            self.metallic_roughness_map, self.metallic_roughness_sampler, uv
        )
        normal_texel = vd.texture_sample(
            self.normal_map, self.normal_sampler, uv
        )
        occlusion_texel = vd.texture_sample(
            self.occlusion_map, self.occlusion_sampler, uv
        )
        emissive_texel = vd.texture_sample(
            self.emissive_map, self.emissive_sampler, uv
        )
        return DefaultLit(
            xyz(tint),
            vd.clamp(params.metallic * metallic_roughness[2], 0.0, 1.0),
            vd.clamp(params.roughness * metallic_roughness[1], 0.0, 1.0),
            mapped_normal(inputs, normal_texel, params.normal_scale),
            1.0 + params.occlusion_strength * (occlusion_texel[0] - 1.0),
            xyz(emissive_texel) * params.emissive,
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

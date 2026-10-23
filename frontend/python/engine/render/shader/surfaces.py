"""Library surface types: binding groups that turn parameters into a shading
model's surface output."""

from __future__ import annotations

import vernon_dsl as vd

from .common import xyz
from .shading import DefaultLit, Unlit
from .surface import GEOMETRY_DATA, SurfaceInputs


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
    def surface(
        self, inputs: SurfaceInputs, geometry: GEOMETRY_DATA
    ) -> DefaultLit:
        uv = inputs.uv
        params = self.params
        tint = (
            vd.texture_sample(self.base_color_map, self.base_color_sampler, uv)
            * params.base_color
            * inputs.color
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
    def surface(self, inputs: SurfaceInputs, geometry: GEOMETRY_DATA) -> Unlit:
        texel = vd.texture_sample(self.color_map, self.color_sampler, inputs.uv)
        tint = texel * self.params.color * inputs.color
        return Unlit(xyz(tint), tint[3])


@vd.struct(shared=True)
class TerrainParams:
    # Meters per repeat of the layer textures; it should divide 1024 so the
    # layers tile seamlessly across terrain patches (geometry.py).
    tile_size: vd.f32
    roughness: vd.f32


@vd.func
def layer_color(
    layers: vd.Texture["2d_array", vd.f32],  # noqa: F722
    sampler: vd.Sampler,
    uv: vd.Vector[vd.f32, 2],
    layer: vd.f32,
) -> vd.Vector[vd.f32, 3]:
    return xyz(vd.texture_sample(layers, sampler, vd.Vector([uv, layer])))


@vd.binding_group
class TerrainSurface:
    params: TerrainParams
    # One layer per terrain layer, in the order of the geometry's layer
    # weights: layer 0 takes what layers 1 to 4 leave.
    layers: vd.Texture["2d_array", vd.f32]  # noqa: F722
    layer_sampler: vd.Sampler

    @vd.func
    def surface(
        self, inputs: SurfaceInputs, geometry: GEOMETRY_DATA
    ) -> DefaultLit:
        weights = geometry.layer_weights(inputs.uv)
        uv = geometry.layer_uv(inputs.uv) / self.params.tile_size
        remainder = vd.clamp(
            1.0 - (weights[0] + weights[1] + weights[2] + weights[3]), 0.0, 1.0
        )
        albedo = (
            layer_color(self.layers, self.layer_sampler, uv, 0.0) * remainder
            + layer_color(self.layers, self.layer_sampler, uv, 1.0) * weights[0]
            + layer_color(self.layers, self.layer_sampler, uv, 2.0) * weights[1]
            + layer_color(self.layers, self.layer_sampler, uv, 3.0) * weights[2]
            + layer_color(self.layers, self.layer_sampler, uv, 4.0) * weights[3]
        )
        return DefaultLit(
            albedo,
            0.0,
            self.params.roughness,
            vd.normalize(inputs.normal),
            1.0,
            vd.Vector([0.0, 0.0, 0.0]),
            1.0,
        )

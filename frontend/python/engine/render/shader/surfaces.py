"""Library surface types: params that turn material parameters into a shading
model's surface output. Every surface leaf is in set 3, the material set."""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .common import xyz
from .shading import DefaultLit, Unlit
from .surface import (
    GEOMETRY_DATA,
    SurfaceContext,
    SurfaceInputs,
    VertexContext,
    VertexInputs,
)
from .water import WATER_ROUGHNESS, water_color, water_normal, water_slope
from .wind import DistanceFade, Wind, fade, sway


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


@vd.params
class DefaultLitSurface:
    # The maps follow glTF 2.0's metallic-roughness model: roughness in the
    # metallic-roughness map's green channel, metalness in its blue channel,
    # occlusion in the occlusion map's red channel, and a tangent-space
    # normal map.
    params: Annotated[DefaultLitParams, vd.uniform(set=3)]
    base_color_map: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=3),
    ]
    base_color_sampler: Annotated[vd.Sampler, vd.resource(set=3)]
    metallic_roughness_map: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=3),
    ]
    metallic_roughness_sampler: Annotated[vd.Sampler, vd.resource(set=3)]
    normal_map: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=3),
    ]
    normal_sampler: Annotated[vd.Sampler, vd.resource(set=3)]
    occlusion_map: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=3),
    ]
    occlusion_sampler: Annotated[vd.Sampler, vd.resource(set=3)]
    emissive_map: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=3),
    ]
    emissive_sampler: Annotated[vd.Sampler, vd.resource(set=3)]

    @vd.func
    def vertex(
        self, vertex: VertexInputs, context: VertexContext
    ) -> VertexInputs:
        return vertex

    @vd.func
    def surface(
        self,
        inputs: SurfaceInputs,
        geometry: GEOMETRY_DATA,
        context: SurfaceContext,
    ) -> DefaultLit:
        return default_lit(self, inputs, context)


@vd.func
def default_lit(
    surface, inputs: SurfaceInputs, context: SurfaceContext
) -> DefaultLit:
    """DefaultLitSurface's shading of any surface with its parameters."""
    uv = inputs.uv
    params = surface.params
    bias = context.texture_bias
    tint = (
        vd.texture_sample_bias(
            surface.base_color_map, surface.base_color_sampler, uv, bias
        )
        * params.base_color
        * inputs.color
    )
    metallic_roughness = vd.texture_sample_bias(
        surface.metallic_roughness_map,
        surface.metallic_roughness_sampler,
        uv,
        bias,
    )
    normal_texel = vd.texture_sample_bias(
        surface.normal_map, surface.normal_sampler, uv, bias
    )
    occlusion_texel = vd.texture_sample_bias(
        surface.occlusion_map, surface.occlusion_sampler, uv, bias
    )
    emissive_texel = vd.texture_sample_bias(
        surface.emissive_map, surface.emissive_sampler, uv, bias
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


TAU = 6.283185307179586


@vd.struct(shared=True)
class PatchTint:
    # rgb: the color a patch's plants turn toward; a: how far at most, 0 for
    # none. A lawn of one color reads as a carpet; drier and lusher patches
    # meters across read as ground.
    color: vd.Vector[vd.f32, 4]


@vd.func
def patch_tint(
    tint: PatchTint, inputs: SurfaceInputs, context: SurfaceContext
) -> SurfaceInputs:
    point = context.world_position(inputs.position)
    # Warped sines whose periods (32, 64, 128 m) divide SPACE_PERIOD, so the
    # patches stay continuous where world positions wrap.
    x = point[0] / 32.0
    y = point[1] / 32.0
    wave = vd.sin(TAU * (x + 0.35 * vd.sin(TAU * y * 0.5))) + vd.sin(
        TAU * (y + 0.4 * vd.sin(TAU * x * 0.25))
    )
    amount = tint.color[3] * vd.clamp(0.15 + 0.45 * wave, 0.0, 1.0)
    rgb = xyz(inputs.color) * (
        vd.Vector([1.0, 1.0, 1.0]) * (1.0 - amount) + xyz(tint.color) * amount
    )
    return SurfaceInputs(
        inputs.position,
        inputs.normal,
        inputs.tangent,
        inputs.uv,
        vd.Vector([rgb[0], rgb[1], rgb[2], inputs.color[3]]),
    )


@vd.params
class FoliageSurface:
    """DefaultLitSurface swaying in its wind and shrinking away with distance
    (wind.py), its color varying in patches across the world. Its parameters
    are DefaultLitSurface's plus `wind`, `distance_fade` and `patch_tint`, so
    a model's glTF material derives from a foliage material as from
    materials/default_lit."""

    params: Annotated[DefaultLitParams, vd.uniform(set=3)]
    wind: Annotated[Wind, vd.uniform(set=3)]
    distance_fade: Annotated[DistanceFade, vd.uniform(set=3)]
    patch_tint: Annotated[PatchTint, vd.uniform(set=3)]
    base_color_map: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=3),
    ]
    base_color_sampler: Annotated[vd.Sampler, vd.resource(set=3)]
    metallic_roughness_map: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=3),
    ]
    metallic_roughness_sampler: Annotated[vd.Sampler, vd.resource(set=3)]
    normal_map: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=3),
    ]
    normal_sampler: Annotated[vd.Sampler, vd.resource(set=3)]
    occlusion_map: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=3),
    ]
    occlusion_sampler: Annotated[vd.Sampler, vd.resource(set=3)]
    emissive_map: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=3),
    ]
    emissive_sampler: Annotated[vd.Sampler, vd.resource(set=3)]

    @vd.func
    def vertex(
        self, vertex: VertexInputs, context: VertexContext
    ) -> VertexInputs:
        return fade(
            self.distance_fade, sway(self.wind, vertex, context), context
        )

    @vd.func
    def surface(
        self,
        inputs: SurfaceInputs,
        geometry: GEOMETRY_DATA,
        context: SurfaceContext,
    ) -> DefaultLit:
        return default_lit(
            self, patch_tint(self.patch_tint, inputs, context), context
        )


@vd.struct(shared=True)
class UnlitParams:
    color: vd.Vector[vd.f32, 4]


@vd.params
class UnlitSurface:
    params: Annotated[UnlitParams, vd.uniform(set=3)]
    color_map: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=3),
    ]
    color_sampler: Annotated[vd.Sampler, vd.resource(set=3)]

    @vd.func
    def vertex(
        self, vertex: VertexInputs, context: VertexContext
    ) -> VertexInputs:
        return vertex

    @vd.func
    def surface(
        self,
        inputs: SurfaceInputs,
        geometry: GEOMETRY_DATA,
        context: SurfaceContext,
    ) -> Unlit:
        texel = vd.texture_sample_bias(
            self.color_map, self.color_sampler, inputs.uv, context.texture_bias
        )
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
    bias: vd.f32,
) -> vd.Vector[vd.f32, 3]:
    return xyz(
        vd.texture_sample_bias(layers, sampler, vd.Vector([uv, layer]), bias)
    )


@vd.params
class TerrainSurface:
    params: Annotated[TerrainParams, vd.uniform(set=3)]
    # One layer per terrain layer, in the order of the geometry's layer
    # weights: layer 0 takes what layers 1 to 4 leave.
    layers: Annotated[
        vd.Texture["2d_array", vd.f32],  # noqa: F722
        vd.resource(set=3),
    ]
    layer_sampler: Annotated[vd.Sampler, vd.resource(set=3)]
    # A tangent-space ripple normal map the water layer flows with (water.py).
    water_normals: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=3),
    ]
    water_sampler: Annotated[vd.Sampler, vd.resource(set=3)]

    @vd.func
    def vertex(
        self, vertex: VertexInputs, context: VertexContext
    ) -> VertexInputs:
        return vertex

    @vd.func
    def surface(
        self,
        inputs: SurfaceInputs,
        geometry: GEOMETRY_DATA,
        context: SurfaceContext,
    ) -> DefaultLit:
        weights = geometry.layer_weights(inputs.uv)
        point = geometry.layer_uv(inputs.uv)
        uv = point / self.params.tile_size
        remainder = vd.clamp(
            1.0 - (weights[0] + weights[1] + weights[2] + weights[3]), 0.0, 1.0
        )
        bias = context.texture_bias
        land = (
            layer_color(self.layers, self.layer_sampler, uv, 0.0, bias)
            * remainder
            + layer_color(self.layers, self.layer_sampler, uv, 1.0, bias)
            * weights[0]
            + layer_color(self.layers, self.layer_sampler, uv, 2.0, bias)
            * weights[1]
            + layer_color(self.layers, self.layer_sampler, uv, 3.0, bias)
            * weights[2]
        )
        # The water layer draws as water (water.py). The ground under it lies
        # at its level surface, so its depth comes as data.
        water = weights[3]
        depth = geometry.water_depth(inputs.uv)
        flow = geometry.flow(inputs.uv)
        slope = water_slope(
            context, self.water_normals, self.water_sampler, point, flow
        )
        albedo = (
            land
            + water_color(
                context,
                self.layers,
                self.layer_sampler,
                point,
                flow,
                self.params.tile_size,
                depth,
                slope,
            )
            * water
        )
        normal = vd.normalize(
            vd.normalize(inputs.normal) * (1.0 - water)
            + water_normal(inputs, slope) * water
        )
        roughness = (
            self.params.roughness * (1.0 - water) + WATER_ROUGHNESS * water
        )
        return DefaultLit(
            albedo,
            0.0,
            roughness,
            normal,
            1.0,
            vd.Vector([0.0, 0.0, 0.0]),
            1.0,
        )

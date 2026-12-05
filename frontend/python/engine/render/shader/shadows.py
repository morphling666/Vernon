"""Cascaded shadow maps of the directional light.

Every cascade is a tile of one depth atlas. The shadow pass draws each tile
with its caster matrix; surfaces sample the atlas through the receiver
matrices. See specs/render/design.md, "Cascaded shadow maps".
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .common import xyz

SHADOW_CASCADES = 4
# Fraction of the normal offset a receiver keeps when it faces the light.
MIN_NORMAL_OFFSET = 0.125


@vd.struct(shared=True)
class ShadowConstants:
    # Camera-relative position to the light clip space of each cascade.
    casters: vd.Tensor[vd.f32, (SHADOW_CASCADES, 4, 4)]
    # Camera-relative position to (atlas texel x, atlas texel y, stored
    # depth, 1) of each cascade.
    receivers: vd.Tensor[vd.f32, (SHADOW_CASCADES, 4, 4)]
    # Texel bounds (min x, min y, max x, max y) of each cascade's tile,
    # inclusive, so filtering never reads a neighbouring tile.
    tiles: vd.Tensor[vd.f32, (SHADOW_CASCADES, 4)]
    # View depth at which each cascade ends; the last used one is the shadow
    # distance.
    splits: vd.Vector[vd.f32, 4]
    # World distance a receiver moves along its normal in each cascade.
    normal_offsets: vd.Vector[vd.f32, 4]
    # xyz: unit camera forward, so dot(position, xyz) is the view depth.
    view_forward: vd.Vector[vd.f32, 4]
    # Fraction of each cascade's depth range over which it fades into the
    # next one, or out at the shadow distance.
    blend: vd.f32
    # 0 when the light casts no shadows.
    cascade_count: vd.u32


@vd.struct(shared=True)
class CascadeConstants:
    index: vd.u32


@vd.params
class ShadowCascade:
    # The per-draw cascade a shadow pass draw renders into, in set 4 so each
    # cascade's binding set binds only it.
    constants: Annotated[CascadeConstants, vd.uniform(set=4)]


@vd.func
def matrix_row(
    matrices: vd.Tensor[vd.f32, (SHADOW_CASCADES, 4, 4)],
    cascade: vd.i32,
    row: vd.i32,
) -> vd.Vector[vd.f32, 4]:
    return vd.Vector(
        [
            matrices[cascade, row, 0],
            matrices[cascade, row, 1],
            matrices[cascade, row, 2],
            matrices[cascade, row, 3],
        ]
    )


@vd.func
def cascade_transform(
    matrices: vd.Tensor[vd.f32, (SHADOW_CASCADES, 4, 4)],
    cascade: vd.i32,
    position: vd.Vector[vd.f32, 3],
) -> vd.Vector[vd.f32, 4]:
    # Indexing a Tensor yields its scalar elements only, so the product of a
    # cascade's matrix is spelled out per row.
    point = vd.Vector([position, 1.0])
    return vd.Vector(
        [
            vd.dot(matrix_row(matrices, cascade, 0), point),
            vd.dot(matrix_row(matrices, cascade, 1), point),
            vd.dot(matrix_row(matrices, cascade, 2), point),
            vd.dot(matrix_row(matrices, cascade, 3), point),
        ]
    )


@vd.func
def tent_weight(tap: vd.i32, fraction: vd.f32) -> vd.f32:
    return 1.0 - fraction if tap == 0 else (fraction if tap == 3 else 1.0)


@vd.func
def cascade_visibility(
    shadows: ShadowConstants,
    shadow_map: vd.Texture["2d", vd.f32],  # noqa: F722
    cascade: vd.i32,
    position: vd.Vector[vd.f32, 3],
) -> vd.f32:
    projected = cascade_transform(shadows.receivers, cascade, position)
    tiles = shadows.tiles
    # Receivers beyond the cascade's far plane are past every caster.
    depth = vd.min(projected[2], 1.0)
    # Texel centers sit at half-integer coordinates.
    x = projected[0] - 0.5
    y = projected[1] - 0.5
    base_x = vd.floor(x)
    base_y = vd.floor(y)
    fraction_x = x - base_x
    fraction_y = y - base_y
    # A 4x4 texel footprint weighted (1 - f, 1, 1, f) per axis equals the
    # mean of a 3x3 grid of bilinearly filtered comparisons.
    lit = 0.0
    for row in range(4):
        texel_y = vd.clamp(
            base_y + vd.f32(row - 1), tiles[cascade, 1], tiles[cascade, 3]
        )
        weight_y = tent_weight(row, fraction_y)
        for column in range(4):
            texel_x = vd.clamp(
                base_x + vd.f32(column - 1),
                tiles[cascade, 0],
                tiles[cascade, 2],
            )
            stored = vd.texture_load(
                shadow_map, vd.Vector([vd.i32(texel_x), vd.i32(texel_y)])
            )[0]
            if depth <= stored:
                lit += tent_weight(column, fraction_x) * weight_y
    return lit / 9.0


@vd.func
def light_visibility(
    shadows: ShadowConstants,
    shadow_map: vd.Texture["2d", vd.f32],  # noqa: F722
    position: vd.Vector[vd.f32, 3],
    normal: vd.Vector[vd.f32, 3],
    light_direction: vd.Vector[vd.f32, 3],
) -> vd.f32:
    count = vd.i32(shadows.cascade_count)
    depth = vd.dot(position, xyz(shadows.view_forward))
    if count == 0:
        return 1.0
    if depth >= shadows.splits[count - 1]:
        return 1.0
    cascade = 0
    for split in range(count - 1):
        if depth >= shadows.splits[split]:
            cascade = split + 1
    begin = 0.0 if cascade == 0 else shadows.splits[cascade - 1]
    end = shadows.splits[cascade]
    # Normal offset grows with the angle to the light, where the texel
    # footprint on the receiver stretches. It never vanishes: facing the
    # light, the casters' slope bias vanishes too, and only the offset covers
    # the rounding between the receiver matrices and the rasterized depth.
    slope = vd.clamp(
        1.0 - vd.dot(normal, light_direction), MIN_NORMAL_OFFSET, 1.0
    )
    offset = normal * (shadows.normal_offsets[cascade] * slope)
    visibility = cascade_visibility(
        shadows, shadow_map, cascade, position + offset
    )
    band = (end - begin) * shadows.blend
    weight = vd.clamp((depth - (end - band)) / vd.max(band, 1e-6), 0.0, 1.0)
    if weight > 0.0:
        if cascade + 1 < count:
            next_offset = normal * (shadows.normal_offsets[cascade + 1] * slope)
            next_visibility = cascade_visibility(
                shadows, shadow_map, cascade + 1, position + next_offset
            )
            visibility = visibility + (next_visibility - visibility) * weight
        else:
            visibility = visibility + (1.0 - visibility) * weight
    return visibility

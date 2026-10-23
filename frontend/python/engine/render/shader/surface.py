"""Contracts between context templates, geometry kinds and surface types.

Positions are camera-relative: the camera sits at the origin of the shading
space, so the view direction is the normalized negated position.

A geometry kind's surface data group (GEOMETRY_DATA) is what a surface reads
from the geometry beyond SurfaceInputs. Every data group provides
`layer_weights(uv) -> vec4`, the weights of layers 1 to 4 with layer 0 taking
the remainder, and `layer_uv(uv) -> vec2`, the coordinates layers tile over.
"""

from __future__ import annotations

import vernon_dsl as vd

GEOMETRY_DATA = vd.specialization("GEOMETRY_DATA", vd.type)


@vd.struct
class VertexInputs:
    position: vd.Vector[vd.f32, 3]
    normal: vd.Vector[vd.f32, 3]
    # xyz: unit direction of increasing u, orthogonal to the normal. w: +1 or
    # -1, so cross(normal, xyz) * w points toward increasing v.
    tangent: vd.Vector[vd.f32, 4]
    uv: vd.Vector[vd.f32, 2]
    # Linear RGBA multiplying the surface's base color and alpha, as glTF's
    # COLOR_0; white for geometry without vertex colors.
    color: vd.Vector[vd.f32, 4]


@vd.struct
class SurfaceInputs:
    position: vd.Vector[vd.f32, 3]
    normal: vd.Vector[vd.f32, 3]
    # Interpolated, so neither unit length nor orthogonal to `normal`.
    tangent: vd.Vector[vd.f32, 4]
    uv: vd.Vector[vd.f32, 2]
    color: vd.Vector[vd.f32, 4]


@vd.struct(shared=True)
class Lighting:
    # xyz: unit direction from the surface toward the light.
    direction: vd.Vector[vd.f32, 4]
    # rgb: light color times intensity.
    radiance: vd.Vector[vd.f32, 4]
    ambient: vd.Vector[vd.f32, 4]

"""Contracts between context templates, geometry kinds and surface types.

Positions are camera-relative: the camera sits at the origin of the shading
space, so the view direction is the normalized negated position.
"""

from __future__ import annotations

import vernon_dsl as vd


@vd.struct
class VertexInputs:
    position: vd.Vector[vd.f32, 3]
    normal: vd.Vector[vd.f32, 3]
    uv: vd.Vector[vd.f32, 2]


@vd.struct
class SurfaceInputs:
    position: vd.Vector[vd.f32, 3]
    normal: vd.Vector[vd.f32, 3]
    uv: vd.Vector[vd.f32, 2]


@vd.struct(shared=True)
class Lighting:
    # xyz: unit direction from the surface toward the light.
    direction: vd.Vector[vd.f32, 4]
    # rgb: light color times intensity.
    radiance: vd.Vector[vd.f32, 4]
    ambient: vd.Vector[vd.f32, 4]

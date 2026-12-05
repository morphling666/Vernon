"""Contracts between context templates, geometry kinds and surface types.

Positions are camera-relative: the camera sits at the origin of the shading
space, so the view direction is the normalized negated position.

A geometry kind's surface data group (GEOMETRY_DATA) is what a surface reads
from the geometry beyond SurfaceInputs. Every data group provides
`layer_weights(uv) -> vec4`, the weights of layers 1 to 4 with layer 0 taking
the remainder, and `layer_uv(uv) -> vec2`, the coordinates layers tile over.

A surface type has one function per stage, as Godot's `vertex()` and
`fragment()` or Filament's `materialVertex` and `material`; the context
templates own the entry points and call them:

- `surface(SurfaceInputs, GEOMETRY_DATA, SurfaceContext)` returns a shading
  model for each pixel.
- `vertex(VertexInputs, VertexContext) -> VertexInputs` returns the vertex
  the surface draws, in the mesh's space, with any attribute changed; a
  static surface returns its input. Every pass, depth and shadows included,
  draws that vertex, and the material declares how far positions may move
  (`max_vertex_offset`) so culling keeps them. Params classes inherit no
  methods, so each surface declares it.

Each reads the clock and placement through its context's methods; what
drives an effect, such as wind, is the surface's own parameters, so the
context templates know no effect.
"""

from __future__ import annotations

import vernon_dsl as vd

GEOMETRY_DATA = vd.specialization("GEOMETRY_DATA", vd.type)


@vd.struct
class VertexInputs:
    # In the mesh's space (+Y up for glTF models).
    position: vd.Vector[vd.f32, 3]
    normal: vd.Vector[vd.f32, 3]
    # xyz: unit direction of increasing u, orthogonal to the normal. w: +1 or
    # -1, so cross(normal, xyz) * w points toward increasing v.
    tangent: vd.Vector[vd.f32, 4]
    uv: vd.Vector[vd.f32, 2]
    # Linear RGBA multiplying the surface's base color and alpha, as glTF's
    # COLOR_0; white for geometry without vertex colors.
    color: vd.Vector[vd.f32, 4]


# f32 keeps the clock and world positions precise by wrapping them: the
# clock every TIME_PERIOD seconds and positions every SPACE_PERIOD meters. A
# material whose temporal frequencies are whole multiples of
# TAU / TIME_PERIOD and spatial ones of TAU / SPACE_PERIOD never sees the
# wrap.
TIME_PERIOD = 4096.0
SPACE_PERIOD = 1024.0


# The stage contexts: what a material's stage function reads besides its
# stage inputs, through methods that stay the contract when the fields
# change. Methods both contexts have share a name and meaning, so a helper
# taking an unannotated context serves either stage.


@vd.struct
class VertexContext:
    """What `vertex()` reads besides its vertex: the instance's placement
    and the clock."""

    # The instance's origin in world meters wrapped to SPACE_PERIOD.
    wrapped_origin: vd.Vector[vd.f32, 3]
    # The rows of the instance's rotation-scale: world = rows . local.
    row0: vd.Vector[vd.f32, 3]
    row1: vd.Vector[vd.f32, 3]
    row2: vd.Vector[vd.f32, 3]
    seconds: vd.f32
    # The instance's origin in world meters relative to the camera, unwrapped
    # and precise at any distance from the world origin.
    camera_origin: vd.Vector[vd.f32, 3]

    @vd.func
    def scene_seconds(self) -> vd.f32:
        """The scene clock in seconds, wrapped to TIME_PERIOD."""
        return self.seconds

    @vd.func
    def world_position(
        self, point: vd.Vector[vd.f32, 3]
    ) -> vd.Vector[vd.f32, 3]:
        """A point of the mesh's space in world meters, wrapped to
        SPACE_PERIOD, as Unreal's Absolute World Position."""
        return self.wrapped_origin + self.local_to_world(point)

    @vd.func
    def camera_distance(self) -> vd.f32:
        """Meters from the camera to the instance's origin."""
        return vd.norm(self.camera_origin)

    @vd.func
    def object_position(self) -> vd.Vector[vd.f32, 3]:
        """The instance's origin in world meters, wrapped to SPACE_PERIOD:
        one phase per object, as Unreal's Object Position."""
        return self.wrapped_origin

    @vd.func
    def local_to_world(
        self, direction: vd.Vector[vd.f32, 3]
    ) -> vd.Vector[vd.f32, 3]:
        """A direction or offset of the mesh's space in world meters."""
        return vd.Vector(
            [
                vd.dot(self.row0, direction),
                vd.dot(self.row1, direction),
                vd.dot(self.row2, direction),
            ]
        )

    @vd.func
    def world_to_local(
        self, direction: vd.Vector[vd.f32, 3]
    ) -> vd.Vector[vd.f32, 3]:
        """A world direction or offset in the mesh's space, which the vertex
        is returned in; the inverse of local_to_world."""
        # The inverse's columns are the cross products of the rows over the
        # determinant.
        column0 = vd.cross(self.row1, self.row2)
        column1 = vd.cross(self.row2, self.row0)
        column2 = vd.cross(self.row0, self.row1)
        determinant = vd.dot(self.row0, column0)
        return (
            column0 * direction[0]
            + column1 * direction[1]
            + column2 * direction[2]
        ) * (1.0 / determinant)


@vd.struct
class SurfaceContext:
    """What `surface()` reads besides its surface inputs: the clock and
    where the camera is."""

    # The camera position wrapped to SPACE_PERIOD.
    camera_wrapped: vd.Vector[vd.f32, 3]
    seconds: vd.f32
    # Mip levels added to the level a material texture samples, through
    # vd.texture_sample_bias; below zero under temporal antialiasing, whose
    # resolve blurs what it samples.
    texture_bias: vd.f32

    @vd.func
    def scene_seconds(self) -> vd.f32:
        """The scene clock in seconds, wrapped to TIME_PERIOD."""
        return self.seconds

    @vd.func
    def world_position(
        self, point: vd.Vector[vd.f32, 3]
    ) -> vd.Vector[vd.f32, 3]:
        """A camera-relative point, such as SurfaceInputs.position, in world
        meters wrapped to SPACE_PERIOD, as Unreal's Absolute World
        Position."""
        return self.camera_wrapped + point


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
    # The sky's reflections (sky_light.py): x, the environment's last mip
    # level; y, the reflections' intensity, 0 without a cube map sky.
    environment: vd.Vector[vd.f32, 4]

"""Geometry kinds: vertex params whose `fetch()` assembles one vertex, and
the surface data params the fragment stage hands to the surface (surface.py).
Mesh kinds read the mesh columns bound as vertex attributes, one row per
corner (geometry_table.h); terrain displaces a shared grid from a height
page."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated

import vernon_dsl as vd

from .common import xyz
from .surface import VertexInputs

# terrain_patch.h's terrain_patch_max_flow_speed in meters per second and
# terrain_patch_max_water_depth in meters.
MAX_FLOW_SPEED = 2.0
MAX_WATER_DEPTH = 4.0


@vd.params
class StaticMesh:
    position: Annotated[vd.Vector[vd.f32, 3], vd.attribute()]
    normal: Annotated[vd.Vector[vd.f32, 3], vd.attribute()]
    tangent: Annotated[vd.Vector[vd.f32, 4], vd.attribute()]
    uv0: Annotated[vd.Vector[vd.f32, 2], vd.attribute()]
    color0: Annotated[vd.Vector[vd.f32, 4], vd.attribute()]

    @vd.func
    def fetch(self) -> VertexInputs:
        return VertexInputs(
            self.position, self.normal, self.tangent, self.uv0, self.color0
        )

    @vd.func
    def fetch_previous_position(self) -> vd.Vector[vd.f32, 3]:
        return self.position

    @vd.func
    def deforms(self) -> bool:
        return False


@vd.func
def bone_row(
    bones: vd.Texture["2d", vd.f32],  # noqa: F722
    joint: vd.i32,
    row: vd.i32,
    p: vd.Vector[vd.f32, 3],
    w: vd.f32,
) -> vd.f32:
    # Texel (row, joint) holds that row of the joint's matrix.
    coefficients = vd.texture_load(bones, vd.Vector([row, joint]))
    return vd.dot(xyz(coefficients), p) + coefficients[3] * w


@vd.func
def bone_transform(
    bones: vd.Texture["2d", vd.f32],  # noqa: F722
    joint: vd.i32,
    p: vd.Vector[vd.f32, 3],
    w: vd.f32,
) -> vd.Vector[vd.f32, 3]:
    # `w` is 1 for points and 0 for directions.
    return vd.Vector(
        [
            bone_row(bones, joint, vd.i32(0), p, w),
            bone_row(bones, joint, vd.i32(1), p, w),
            bone_row(bones, joint, vd.i32(2), p, w),
        ]
    )


@vd.params
class SkinnedMesh:
    mesh: StaticMesh
    joints: Annotated[vd.Vector[vd.i32, 4], vd.attribute()]
    weights: Annotated[vd.Vector[vd.f32, 4], vd.attribute()]
    # RGBA32F, 4 texels wide and one row per joint: the joint's row-major
    # matrix, read without filtering so the vertex stage needs no storage.
    bones: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=2),
    ]
    # `bones` of the pose the previous frame drew.
    previous_bones: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=2),
    ]

    @vd.func
    def skin(
        self,
        bones: vd.Texture["2d", vd.f32],  # noqa: F722
        value: vd.Vector[vd.f32, 3],
        w: vd.f32,
    ) -> vd.Vector[vd.f32, 3]:
        result = (
            bone_transform(bones, self.joints[0], value, w) * self.weights[0]
        )
        result = (
            result
            + bone_transform(bones, self.joints[1], value, w) * self.weights[1]
        )
        result = (
            result
            + bone_transform(bones, self.joints[2], value, w) * self.weights[2]
        )
        result = (
            result
            + bone_transform(bones, self.joints[3], value, w) * self.weights[3]
        )
        return result

    @vd.func
    def fetch(self) -> VertexInputs:
        rest = self.mesh.fetch()
        return VertexInputs(
            self.skin(self.bones, rest.position, 1.0),
            self.skin(self.bones, rest.normal, 0.0),
            vd.Vector(
                [
                    self.skin(self.bones, xyz(rest.tangent), 0.0),
                    rest.tangent[3],
                ]
            ),
            rest.uv,
            rest.color,
        )

    @vd.func
    def fetch_previous_position(self) -> vd.Vector[vd.f32, 3]:
        return self.skin(self.previous_bones, self.mesh.position, 1.0)

    @vd.func
    def deforms(self) -> bool:
        return True


# A DeformedMesh's particle textures hold this many particles per row, and its
# embedding texture this many points, four texels each, per row
# (mesh_geometry_passes.cpp's particle_row and embedding_row).
PARTICLE_ROW = 1024
EMBEDDING_ROW = 256


@vd.func
def particle(
    particles: vd.Texture["2d", vd.f32],  # noqa: F722
    index: vd.i32,
) -> vd.Vector[vd.f32, 3]:
    row = vd.i32(PARTICLE_ROW)
    return xyz(
        vd.texture_load(particles, vd.Vector([index % row, index // row]))
    )


@vd.func
def least_turn(
    axis: vd.Vector[vd.f32, 3],
    along: vd.Vector[vd.f32, 3],
    offset: vd.Vector[vd.f32, 3],
) -> vd.Vector[vd.f32, 3]:
    # `offset` turned by the least rotation taking `axis` to `along`: with
    # unit a and b, c = a . b and w = a x b, R v = c v + w x v + w (w . v) /
    # (1 + c). A zero axis, a vanished `along` or a reversal leave it as is.
    turned = offset
    if vd.dot(axis, axis) * vd.dot(along, along) > 0.0:
        a = vd.normalize(axis)
        b = vd.normalize(along)
        c = vd.dot(a, b)
        w = vd.cross(a, b)
        if c > -0.999:
            turned = (
                offset * c
                + vd.cross(w, offset)
                + w * (vd.dot(w, offset) / (1.0 + c))
            )
    return turned


@vd.params
class DeformedMesh:
    # A mesh its proxy's particles carry (geometry/common/mesh_embedding.hpp):
    # each corner names its point and the point's ring, and the embedding
    # texture holds per point its four particle corners (as floats), their
    # weights, its rest offset and its rest axis, one texel each.
    mesh: StaticMesh
    point: Annotated[vd.i32, vd.attribute()]
    ring: Annotated[vd.Vector[vd.i32, 4], vd.attribute()]
    embedding: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=2),
    ]
    # RGBA32F, the particles' positions in the proxy's local space, read
    # without filtering like `SkinnedMesh.bones`.
    particles: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=2),
    ]
    # `particles` where the previous frame drew them.
    previous_particles: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=2),
    ]

    @vd.func
    def place(
        self,
        particles: vd.Texture["2d", vd.f32],  # noqa: F722
        point: vd.i32,
    ) -> vd.Vector[vd.f32, 3]:
        per_row = vd.i32(EMBEDDING_ROW)
        column = (point % per_row) * vd.i32(4)
        row = point // per_row
        corners = vd.texture_load(self.embedding, vd.Vector([column, row]))
        weights = vd.texture_load(
            self.embedding, vd.Vector([column + vd.i32(1), row])
        )
        offset = xyz(
            vd.texture_load(
                self.embedding, vd.Vector([column + vd.i32(2), row])
            )
        )
        axis = xyz(
            vd.texture_load(
                self.embedding, vd.Vector([column + vd.i32(3), row])
            )
        )
        before = particle(particles, vd.i32(corners[1]))
        after = particle(particles, vd.i32(corners[2]))
        blend = (
            particle(particles, vd.i32(corners[0])) * weights[0]
            + before * weights[1]
            + after * weights[2]
            + particle(particles, vd.i32(corners[3])) * weights[3]
        )
        return blend + least_turn(axis, after - before, offset)

    @vd.func
    def fetch(self) -> VertexInputs:
        rest = self.mesh.fetch()
        along = self.place(self.particles, self.ring[0]) - self.place(
            self.particles, self.ring[2]
        )
        across = self.place(self.particles, self.ring[1]) - self.place(
            self.particles, self.ring[3]
        )
        normal = vd.normalize(vd.cross(along, across))
        tangent = vd.normalize(along - normal * vd.dot(normal, along))
        return VertexInputs(
            self.place(self.particles, self.point),
            normal,
            vd.Vector([tangent, rest.tangent[3]]),
            rest.uv,
            rest.color,
        )

    @vd.func
    def fetch_previous_position(self) -> vd.Vector[vd.f32, 3]:
        return self.place(self.previous_particles, self.point)

    @vd.func
    def deforms(self) -> bool:
        return True


@vd.params
class ParticleMesh:
    # One small shape per particle (mesh_geometry.h `particleMesh`): each
    # corner names its particle, and the mesh's positions are the corners'
    # offsets from it, which translate with it unturned.
    mesh: StaticMesh
    owner: Annotated[vd.i32, vd.attribute()]
    # As `DeformedMesh.particles`.
    particles: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=2),
    ]
    previous_particles: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=2),
    ]

    @vd.func
    def fetch(self) -> VertexInputs:
        rest = self.mesh.fetch()
        return VertexInputs(
            particle(self.particles, self.owner) + rest.position,
            rest.normal,
            rest.tangent,
            rest.uv,
            rest.color,
        )

    @vd.func
    def fetch_previous_position(self) -> vd.Vector[vd.f32, 3]:
        return (
            particle(self.previous_particles, self.owner) + self.mesh.position
        )

    @vd.func
    def deforms(self) -> bool:
        return True


@vd.params
class MeshSurfaceData:
    # A mesh is one layer and tiles it over its own uv.
    @vd.func
    def layer_weights(self, uv: vd.Vector[vd.f32, 2]) -> vd.Vector[vd.f32, 4]:
        return vd.Vector([0.0, 0.0, 0.0, 0.0])

    @vd.func
    def layer_uv(self, uv: vd.Vector[vd.f32, 2]) -> vd.Vector[vd.f32, 2]:
        return uv

    @vd.func
    def flow(self, uv: vd.Vector[vd.f32, 2]) -> vd.Vector[vd.f32, 2]:
        return vd.Vector([0.0, 0.0])

    @vd.func
    def water_depth(self, uv: vd.Vector[vd.f32, 2]) -> vd.f32:
        return 0.0


@vd.struct(shared=True)
class TerrainPatch:
    # The cube face's frame (xyz): its a and b axes and its normal. A face
    # point (a, b) lies along a * face_a + b * face_b + face_normal.
    face_a: vd.Vector[vd.f32, 4]
    face_b: vd.Vector[vd.f32, 4]
    face_normal: vd.Vector[vd.f32, 4]
    # xy: the patch center (a, b) on the face; z: the patch's extent in a
    # and in b.
    center_extent: vd.Vector[vd.f32, 4]
    radius: vd.f32
    # How far skirt vertices hang below their edge vertex.
    skirt_depth: vd.f32
    # The lowest and highest height, which the 8-bit height codes span.
    height_min: vd.f32
    height_max: vd.f32
    # Grid cells per side; the grid has resolution + 1 vertices per side.
    resolution: vd.i32
    # 1 for a patch on a plane, where face point (a, b) lies at
    # (a * face_a + b * face_b) * radius; 0 on the sphere of `radius`.
    plane: vd.u32


@vd.func
def patch_point(
    patch: TerrainPatch,
    column: vd.f32,
    row: vd.f32,
    height: vd.f32,
) -> vd.Vector[vd.f32, 3]:
    # The point `height` above the surface at a grid vertex, relative to the
    # patch center's point on it. On the sphere, the difference of the two unit
    # directions is formed from the small face offset `d` rather than by
    # subtracting them, which would lose about half a meter at Earth radius.
    cells = vd.f32(patch.resolution)
    extent = patch.center_extent[2]
    delta_a = (column / cells - 0.5) * extent
    delta_b = (row / cells - 0.5) * extent
    center_a = patch.center_extent[0]
    center_b = patch.center_extent[1]
    d = xyz(patch.face_a) * delta_a + xyz(patch.face_b) * delta_b
    c = (
        xyz(patch.face_a) * center_a
        + xyz(patch.face_b) * center_b
        + xyz(patch.face_normal)
    )
    center_square = center_a * center_a + center_b * center_b + 1.0
    growth = 2.0 * (center_a * delta_a + center_b * delta_b) + (
        delta_a * delta_a + delta_b * delta_b
    )
    center_length = vd.sqrt(center_square)
    point_length = vd.sqrt(center_square + growth)
    shift = d / point_length - c * (
        growth / ((point_length + center_length) * point_length * center_length)
    )
    point = shift * patch.radius + (c + d) * (height / point_length)
    if patch.plane != vd.u32(0):
        point = d * patch.radius + xyz(patch.face_normal) * height
    return point


@vd.params
class Terrain:
    # (column, row, skirt) of a vertex of the shared grid; skirt is 1 for the
    # skirt vertices hanging below an edge vertex and 0 on the grid.
    grid: Annotated[vd.Vector[vd.f32, 3], vd.attribute()]
    patch: Annotated[TerrainPatch, vd.uniform(set=2)]
    # R8 UNorm, one texel per grid vertex: texel (column, row) codes its
    # height above the sphere between the patch's height_min and height_max
    # (terrain_patch.h's TerrainHeightCodes).
    heights: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=2),
    ]

    @vd.func
    def height(self, column: vd.f32, row: vd.f32) -> vd.f32:
        # Grid coordinates are whole numbers, so the conversion is exact.
        texel = vd.Vector([vd.i32(column), vd.i32(row)])
        code = vd.texture_load(self.heights, texel)[0]
        return self.patch.height_min + code * (
            self.patch.height_max - self.patch.height_min
        )

    @vd.func
    def point(self, column: vd.f32, row: vd.f32) -> vd.Vector[vd.f32, 3]:
        last = vd.f32(self.patch.resolution)
        clamped_column = vd.clamp(column, 0.0, last)
        clamped_row = vd.clamp(row, 0.0, last)
        return patch_point(
            self.patch,
            clamped_column,
            clamped_row,
            self.height(clamped_column, clamped_row),
        )

    @vd.func
    def fetch(self) -> VertexInputs:
        column = self.grid[0]
        row = self.grid[1]
        # Central differences, one-sided at the patch's edges.
        along_a = self.point(column + 1.0, row) - self.point(column - 1.0, row)
        along_b = self.point(column, row + 1.0) - self.point(column, row - 1.0)
        # The face's a and b axes cross to its outward normal.
        normal = vd.normalize(vd.cross(along_a, along_b))
        tangent = vd.normalize(along_a - normal * vd.dot(normal, along_a))
        drop = self.grid[2] * self.patch.skirt_depth
        position = patch_point(
            self.patch, column, row, self.height(column, row) - drop
        )
        cells = vd.f32(self.patch.resolution)
        return VertexInputs(
            position,
            normal,
            vd.Vector([tangent, 1.0]),
            vd.Vector([self.grid[0] / cells, self.grid[1] / cells]),
            vd.Vector([1.0, 1.0, 1.0, 1.0]),
        )

    @vd.func
    def fetch_previous_position(self) -> vd.Vector[vd.f32, 3]:
        return self.fetch().position

    @vd.func
    def deforms(self) -> bool:
        return False


@vd.struct(shared=True)
class TerrainLayers:
    # The patch's lower corner along a and b, in meters along the surface,
    # wrapped to [0, 1024) so layers tile seamlessly across patches whose
    # tile sizes divide 1024 m.
    origin: vd.Vector[vd.f32, 2]
    # The patch's side length in meters along the surface.
    extent: vd.f32


@vd.params
class TerrainSurfaceData:
    layers: Annotated[TerrainLayers, vd.uniform(set=2)]
    # RGBA8 over the patch's uv, one texel per grid cell: the weights of
    # layers 1 to 4.
    weights: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=2),
    ]
    weight_sampler: Annotated[vd.Sampler, vd.resource(set=2)]
    # RGBA8 over the patch's uv like `weights`, coded as terrain_patch.h's
    # TerrainPatch::water: the water's velocity along the face's a and b
    # axes, then its depth below its surface.
    water: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=2),
    ]

    @vd.func
    def layer_weights(self, uv: vd.Vector[vd.f32, 2]) -> vd.Vector[vd.f32, 4]:
        return vd.texture_sample(self.weights, self.weight_sampler, uv)

    @vd.func
    def flow(self, uv: vd.Vector[vd.f32, 2]) -> vd.Vector[vd.f32, 2]:
        """The water's velocity in meters per second along the layer uv."""
        coded = vd.texture_sample(self.water, self.weight_sampler, uv)
        return (vd.Vector([coded[0], coded[1]]) * 255.0 - 128.0) * (
            MAX_FLOW_SPEED / 127.0
        )

    @vd.func
    def water_depth(self, uv: vd.Vector[vd.f32, 2]) -> vd.f32:
        """The water's depth in meters below its surface, 0 where dry."""
        return (
            vd.texture_sample(self.water, self.weight_sampler, uv)[2]
            * MAX_WATER_DEPTH
        )

    @vd.func
    def layer_uv(self, uv: vd.Vector[vd.f32, 2]) -> vd.Vector[vd.f32, 2]:
        return self.layers.origin + uv * self.layers.extent


@dataclass(frozen=True)
class GeometryKind:
    vertex: type
    # The surface data params the kind's fragment stage reads.
    data: type


GEOMETRY_KINDS = (
    GeometryKind(StaticMesh, MeshSurfaceData),
    GeometryKind(SkinnedMesh, MeshSurfaceData),
    GeometryKind(DeformedMesh, MeshSurfaceData),
    GeometryKind(ParticleMesh, MeshSurfaceData),
    GeometryKind(Terrain, TerrainSurfaceData),
)

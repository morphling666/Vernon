"""Geometry kinds: binding groups whose `fetch(vertex_index)` pulls one
vertex from storage buffers."""

from __future__ import annotations

import vernon_dsl as vd

from .common import xyz
from .surface import VertexInputs


@vd.struct(shared=True)
class IndexRange:
    # Draws start `vertex_index` at zero on every backend; the range applies
    # the sub-mesh offsets, because HLSL SV_VertexID excludes the draw's
    # first vertex while GLSL and SPIR-V include it.
    first_index: vd.u32
    base_vertex: vd.u32


@vd.func
def read3(
    table: vd.TensorView[vd.f32, (vd.dyn, 3), vd.read], row: vd.u32
) -> vd.Vector[vd.f32, 3]:
    return vd.Vector([table[row, 0], table[row, 1], table[row, 2]])


@vd.func
def read4(
    table: vd.TensorView[vd.f32, (vd.dyn, 4), vd.read], row: vd.u32
) -> vd.Vector[vd.f32, 4]:
    return vd.Vector(
        [table[row, 0], table[row, 1], table[row, 2], table[row, 3]]
    )


@vd.binding_group
class StaticMesh:
    index_range: IndexRange
    positions: vd.TensorView[vd.f32, (vd.dyn, 3), vd.read]
    normals: vd.TensorView[vd.f32, (vd.dyn, 3), vd.read]
    tangents: vd.TensorView[vd.f32, (vd.dyn, 4), vd.read]
    uvs: vd.TensorView[vd.f32, (vd.dyn, 2), vd.read]
    indices: vd.TensorView[vd.u32, (vd.dyn,), vd.read]

    @vd.func
    def vertex(self, vertex_index: vd.u32) -> vd.u32:
        corner = self.index_range.first_index + vertex_index
        return self.indices[corner] + self.index_range.base_vertex

    @vd.func
    def fetch(self, vertex_index: vd.u32) -> VertexInputs:
        v = self.vertex(vertex_index)
        return VertexInputs(
            read3(self.positions, v),
            read3(self.normals, v),
            read4(self.tangents, v),
            vd.Vector([self.uvs[v, 0], self.uvs[v, 1]]),
        )


@vd.func
def bone_transform(
    bones: vd.TensorView[vd.f32, (vd.dyn, 4, 4), vd.read],
    joint: vd.u32,
    p: vd.Vector[vd.f32, 3],
    w: vd.f32,
) -> vd.Vector[vd.f32, 3]:
    # Bones are row-major [joint, row, column]; `w` is 1 for points and 0
    # for directions.
    x = (
        bones[joint, 0, 0] * p[0]
        + bones[joint, 0, 1] * p[1]
        + bones[joint, 0, 2] * p[2]
        + bones[joint, 0, 3] * w
    )
    y = (
        bones[joint, 1, 0] * p[0]
        + bones[joint, 1, 1] * p[1]
        + bones[joint, 1, 2] * p[2]
        + bones[joint, 1, 3] * w
    )
    z = (
        bones[joint, 2, 0] * p[0]
        + bones[joint, 2, 1] * p[1]
        + bones[joint, 2, 2] * p[2]
        + bones[joint, 2, 3] * w
    )
    return vd.Vector([x, y, z])


@vd.binding_group
class SkinnedMesh:
    mesh: StaticMesh
    joints: vd.TensorView[vd.u32, (vd.dyn, 4), vd.read]
    weights: vd.TensorView[vd.f32, (vd.dyn, 4), vd.read]
    bones: vd.TensorView[vd.f32, (vd.dyn, 4, 4), vd.read]

    @vd.func
    def skin(
        self, v: vd.u32, value: vd.Vector[vd.f32, 3], w: vd.f32
    ) -> vd.Vector[vd.f32, 3]:
        result = (
            bone_transform(self.bones, self.joints[v, 0], value, w)
            * (self.weights[v, 0])
        )
        result = (
            result
            + bone_transform(self.bones, self.joints[v, 1], value, w)
            * (self.weights[v, 1])
        )
        result = (
            result
            + bone_transform(self.bones, self.joints[v, 2], value, w)
            * (self.weights[v, 2])
        )
        result = (
            result
            + bone_transform(self.bones, self.joints[v, 3], value, w)
            * (self.weights[v, 3])
        )
        return result

    @vd.func
    def fetch(self, vertex_index: vd.u32) -> VertexInputs:
        rest = self.mesh.fetch(vertex_index)
        v = self.mesh.vertex(vertex_index)
        return VertexInputs(
            self.skin(v, rest.position, 1.0),
            self.skin(v, rest.normal, 0.0),
            vd.Vector([self.skin(v, xyz(rest.tangent), 0.0), rest.tangent[3]]),
            rest.uv,
        )


GEOMETRY_KINDS = (StaticMesh, SkinnedMesh)

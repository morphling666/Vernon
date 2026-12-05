#ifndef VERNON_MODEL_SOURCE_MESH_H
#define VERNON_MODEL_SOURCE_MESH_H

#include "asset/source_file.h"
#include "model/model_assets.h"

#include <string>
#include <string_view>

namespace vernon {

/// A mesh asset's source data (assets/design.md, "Layer rule"), the `.vmesh` beside its `.mesh.json`: the mesh as
/// import gave it, before `buildMesh` derives what drawing needs, and the skin naming the bones its joint indices
/// weight. Every column is kept, whatever produced it: a column import computed, such as glTF's flat normals, is what
/// the file means rather than a cook setting.
struct SourceMesh {
    geometry::SurfaceMesh mesh;
    Option<MeshSkin> skin;

    /// The mesh is valid and every edge belongs to a face, since only faces' edges are stored; a skin, present exactly
    /// with joint indices and weights, holds one inverse bind per bone.
    Result<Unit, std::string> validate() const;
};

template <> struct SourceType<SourceMesh> {
    static constexpr std::string_view extension = ".vmesh";
    static constexpr u32 magic = 0x53534D56; // "VMSS"
    static constexpr u16 version = 1;
    static constexpr u16 oldest = 1;
};

/// Positions, then the polygons as face sizes and corner points face after face from each face's first corner, the
/// order `SurfaceMesh::fromPolygons` numbers corners and edges in. Then each column but positions as its name, domain,
/// element type and values: corner columns in that corner order, edge columns in that edge order, so both load onto
/// the elements they were written for. Element types are u32, i32, f32, 2-, 3- and 4-float vectors, 4-int vectors
/// and string lists; a column of another type cannot be stored.
Result<Unit, std::string> encodeSource(BinarySerializer &out, const SourceMesh &mesh);
void decodeSource(ArtifactDecoder &in, SourceMesh &mesh, u16 version);

} // namespace vernon

#endif

#ifndef VERNON_RENDER_MESH_GEOMETRY_PASSES_H
#define VERNON_RENDER_MESH_GEOMETRY_PASSES_H

#include "render/frame/geometry_kind_passes.h"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace vernon::render {

/// The StaticMesh binding group of every pass's own variant.
constexpr const char *mesh_geometry_group = "geometry.";

/// One mesh's columns as vertex attributes with a row per corner, bound under `group` (`geometry.`, or the nested mesh
/// of a skinned one) after the pass's binding `prefix`: corner columns as they are and positions gathered from their
/// points, and color0 white for a mesh without it. Rows of corners that are not representatives are never read.
struct MeshBuffers {
    std::shared_ptr<DeviceBuffer> position;
    std::shared_ptr<DeviceBuffer> normal;
    std::shared_ptr<DeviceBuffer> tangent;
    std::shared_ptr<DeviceBuffer> uv0;
    std::shared_ptr<DeviceBuffer> color0;
    std::shared_ptr<DeviceBuffer> indices;
    u64 corners{};
    /// What the buffers hold: the revisions of position, normal, tangent, uv0 and color0 (0 while the mesh has no
    /// color0), and the indices.
    std::array<u64, 5> revisions{};
    std::vector<u32> uploaded_indices;

    /// The buffers of a row of a mesh kind.
    static Result<MeshBuffers, std::string> create(const Geometry &geometry);
    /// A single corner for the pass-wide placeholder binding, which every draw's set overrides.
    static Result<MeshBuffers, std::string> placeholder();

    /// Uploads what `geometry`, a write of the buffers' geometry, changed: the gathered positions whole when they
    /// changed, the written ranges of the corner columns, and the indices when they differ. Device uploads are
    /// queue-ordered, so frames submitted earlier still read the old rows. Returns the bytes uploaded.
    Result<u64, std::string> update(const Geometry &geometry);

    Result<Unit, std::string> bind(program::ProgramBindingSet &bindings, const std::string &prefix,
                                   const std::string &group) const;

    program::ProgramIndexedDraw draw(const GeometrySection &section) const { return indexedDraw(indices, section); }

    bool valid() const {
        return position != nullptr && normal != nullptr && tangent != nullptr && uv0 != nullptr && color0 != nullptr &&
               indices != nullptr;
    }
};

} // namespace vernon::render

#endif

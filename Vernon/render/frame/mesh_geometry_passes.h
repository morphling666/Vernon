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
    std::shared_ptr<backend::DeviceBuffer> position;
    std::shared_ptr<backend::DeviceBuffer> normal;
    std::shared_ptr<backend::DeviceBuffer> tangent;
    std::shared_ptr<backend::DeviceBuffer> uv0;
    std::shared_ptr<backend::DeviceBuffer> color0;
    std::shared_ptr<backend::DeviceBuffer> indices;
    u64 corners{};

    /// The buffers of a row of a mesh kind.
    static Result<MeshBuffers, std::string> create(const Geometry &geometry);
    /// A single corner for the pass-wide placeholder binding, which every draw's set overrides.
    static Result<MeshBuffers, std::string> placeholder();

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

#ifndef VERNON_SCENE_IMPORTED_MESH_H
#define VERNON_SCENE_IMPORTED_MESH_H

#include "geometry/surface_mesh/surface_mesh.h"

#include <string>
#include <vector>

namespace vernon {

/// A mesh as a file lists it: points, and polygons of corners that may carry their own normal, uv and color.
struct ImportedMesh {
    struct Corner {
        u32 point{};
        Option<Eigen::Vector3f> normal;
        Option<Eigen::Vector2f> uv;
        /// Linear RGBA.
        Option<Eigen::Vector4f> color;
    };

    std::vector<Eigen::Vector3f> points;
    /// Empty, or four joint influences per point.
    std::vector<Eigen::Vector4i> joints;
    std::vector<Eigen::Vector4f> weights;
    /// The corners of every face in ccw order, face after face.
    std::vector<Corner> corners;
    std::vector<u32> face_sizes;
    std::vector<u32> face_slots;
    std::vector<std::string> slot_names;

    void addFace(std::vector<Corner> face, u32 slot);
};

/// The description of `mesh`. Without any corner normal it has no normal attribute, so the mesh build computes them;
/// otherwise a corner without one takes its face's flat normal. Corners without a uv take (0, 0): a file without
/// texture coordinates leaves textures nothing to address. Without any corner color it has no color0; otherwise a
/// corner without one is white, the color a file's uncolored corners draw with. Coincident points with equal joint
/// influences become one point, since glTF and Assimp split vertices along uv and normal seams and the description
/// keeps those on corners. Faces the description cannot hold, such as ones repeating a point, are dropped with a
/// warning.
Result<geometry::SurfaceMesh, std::string> describeImportedMesh(const ImportedMesh &mesh, const std::string &source);

} // namespace vernon

#endif

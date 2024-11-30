#ifndef VERNON_GEOMETRY_SURFACE_MESH_LOD_H
#define VERNON_GEOMETRY_SURFACE_MESH_LOD_H

#include "geometry/common/box.hpp"
#include "surface_mesh.h"

namespace Vernon {
namespace Geometry {

enum class DataType { U8, U16, U32, U64, I8, I16, I32, I64, F32, F64 };

class BoxMesh : public SurfaceMesh {
public:
    BoxMesh(Eigen::Vector3f width_height_depth = Eigen::Vector3f::Ones(),
            Eigen::Vector3f center = Eigen::Vector3f::Zero(), Eigen::Matrix3f orient = Eigen::Matrix3f::Identity());

private:
    void buildMesh();
    Box3f _box;
    std::array<Eigen::Vector3f, 8> box_vertex;
};

} // namespace Geometry
} // namespace Vernon

#endif
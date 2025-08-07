#ifndef VERNON_GEOMETRY_SPHERE_MESH_H
#define VERNON_GEOMETRY_SPHERE_MESH_H

#include "geometry/common/sphere.hpp"
#include "surface_mesh.h"

namespace vernon {
namespace geometry {

class SphereMeshCreator : public SurfaceMeshCreator {
public:
    SphereMeshCreator(float radius = 0.5f, Eigen::Vector3f center = Eigen::Vector3f::Zero());

private:
    void buildMeshDesc(SurfaceMeshDescriptor *desc) override;
    Sphere3f sphere_;
    int latitude_level_;
    int longitude_level_;
};

} // namespace geometry
} // namespace vernon

#endif
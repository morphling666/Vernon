#ifndef VERNON_GEOMETRY_SPHERE_MESH_H
#define VERNON_GEOMETRY_SPHERE_MESH_H

#include "geometry/common/sphere.hpp"
#include "surface_mesh.h"

namespace vernon {
namespace geometry {

class SphereMesh : public SurfaceMesh {
public:
    SphereMesh(float radius = 0.5f, Eigen::Vector3f center = Eigen::Vector3f::Zero());

private:
    void buildMesh();
    Sphere3f _sphere;
    int latitude_level;
    int longitude_level;
};

} // namespace geometry
} // namespace vernon

#endif
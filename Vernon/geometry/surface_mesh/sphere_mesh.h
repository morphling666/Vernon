#ifndef VERNON_GEOMETRY_SPHERE_MESH_H
#define VERNON_GEOMETRY_SPHERE_MESH_H

#include "geometry/common/sphere.hpp"
#include "surface_mesh.h"

namespace Vernon {
namespace Geometry {

class SphereSurfaceMesh : public SurfaceMesh {
public:
    SphereSurfaceMesh(float radius = 0.5f, Eigen::Vector3f center = Eigen::Vector3f::Zero());

private:
    void buildMesh();
    Sphere3f _sphere;
    int latitude_level;
    int longitude_level;
};

} // namespace Geometry
} // namespace Vernon

#endif
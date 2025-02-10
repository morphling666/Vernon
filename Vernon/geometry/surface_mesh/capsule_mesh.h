#ifndef VERNON_GEOMETRY_CAPSULE_MESH_H
#define VERNON_GEOMETRY_CAPSULE_MESH_H

#include "geometry/common/capsule.hpp"
#include "surface_mesh.h"

namespace Vernon {
namespace Geometry {

class CapsuleMesh : public SurfaceMesh {
public:
    CapsuleMesh(float length, float radius);
    CapsuleMesh(Eigen::Vector3f start, Eigen::Vector3f end, float radius);

private:
    void buildMesh();
    Capsule3f _capsule;
    int latitude_level;
    int longitude_level;
};

} // namespace Geometry
} // namespace Vernon

#endif
#ifndef VERNON_CAPSULE_MESH_H
#define VERNON_CAPSULE_MESH_H

#include "geometry/common/capsule.hpp"
#include "surface_mesh.h"

namespace Vernon {
namespace Geometry {

class CapsuleMesh : public SurfaceMesh, public Capsule3f {
public:
    CapsuleMesh();
    CapsuleMesh(Eigen::Vector3f start_point, Eigen::Vector3f end_point, float radius);
    void quadMesh();
    void triangleMesh();
};

} // namespace Geometry
} // namespace Vernon

#endif
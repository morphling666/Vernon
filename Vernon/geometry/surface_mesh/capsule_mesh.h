#ifndef VERNON_GEOMETRY_CAPSULE_MESH_H
#define VERNON_GEOMETRY_CAPSULE_MESH_H

#include "geometry/common/capsule.hpp"
#include "surface_mesh.h"

namespace vernon {
namespace geometry {

class CapsuleMeshCreator : public SurfaceMeshCreator {
public:
    CapsuleMeshCreator(float length, float radius);
    CapsuleMeshCreator(Eigen::Vector3f start, Eigen::Vector3f end, float radius);

private:
    void buildMeshDesc(SurfaceMeshDescriptor *desc) override;
    Capsule3f capsule_;
    int latitude_level_;
    int longitude_level_;
};

} // namespace geometry
} // namespace vernon

#endif
#ifndef VERNON_GEOMETRY_CYLINDER_MESH_H
#define VERNON_GEOMETRY_CYLINDER_MESH_H

#include "geometry/common/cylinder.hpp"
#include "surface_mesh.h"

namespace vernon {
namespace geometry {

class CylinderMeshCreator : public SurfaceMeshCreator {
public:
    CylinderMeshCreator(float length = 1.0f, float radius = 0.2f);

private:
    void buildMeshDesc(SurfaceMeshDescriptor *desc) override;
    Cylinderf cylinder_;
    // int latitude_level;
    int longitude_level_;
};

} // namespace geometry
} // namespace vernon

#endif
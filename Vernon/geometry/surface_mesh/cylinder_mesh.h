#ifndef VERNON_GEOMETRY_CYLINDER_MESH_H
#define VERNON_GEOMETRY_CYLINDER_MESH_H

#include "geometry/common/cylinder.hpp"
#include "surface_mesh.h"

namespace vernon {
namespace geometry {

class CylinderMesh : public SurfaceMesh {
public:
    CylinderMesh(float length = 1.0f, float radius = 0.2f);

private:
    void buildMesh();
    Cylinderf _cylinder;
    // int latitude_level;
    int longitude_level;
};

} // namespace geometry
} // namespace vernon

#endif
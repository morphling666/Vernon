#ifndef VERNON_GEOMETRY_CYLINDER_MESH_H
#define VERNON_GEOMETRY_CYLINDER_MESH_H

#include "geometry/common/cylinder.hpp"
#include "surface_mesh.h"

namespace Vernon {
namespace Geometry {

class CylinderMesh : public SurfaceMesh {
public:
    CylinderMesh(float radius, float length);

private:
    void buildMesh();
    Cylinderf _cylinder;
    // int latitude_level;
    int longitude_level;
};

} // namespace Geometry
} // namespace Vernon

#endif
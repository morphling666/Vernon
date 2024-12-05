#ifndef VERNON_GEOMETRY_PLANE_MESH_H
#define VERNON_GEOMETRY_PLANE_MESH_H

#include "geometry/common/plane.hpp"
#include "surface_mesh.h"

namespace Vernon {
namespace Geometry {
class PlaneMesh : public SurfaceMesh {
public:
    PlaneMesh(float m = 1.0f, float n = 1.0f, int m_level = 1, int n_level = 1);

protected:
    void buildMesh();
    HyperPlane<float, 3> _plane;
    float _m;
    float _n;
    int _m_level;
    int _n_level;
};
} // namespace Geometry
} // namespace Vernon

#endif
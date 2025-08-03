#ifndef VERNON_GEOMETRY_PLANE_MESH_H
#define VERNON_GEOMETRY_PLANE_MESH_H

#include "geometry/common/plane.hpp"
#include "surface_mesh.h"

namespace vernon {
namespace geometry {

class PlaneMeshCreator : public SurfaceMeshCreator {
public:
    PlaneMeshCreator(float m = 1.0f, float n = 1.0f, int m_level = 1, int n_level = 1);

protected:
    void buildMeshDesc(SurfaceMeshDescriptor *desc) override;
    HyperPlane<float, 3> plane_;
    float m_;
    float n_;
    int m_level_;
    int n_level_;
};

} // namespace geometry
} // namespace vernon

#endif
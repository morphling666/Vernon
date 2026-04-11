#ifndef VERNON_GEOMETRY_TORUS_MESH_H
#define VERNON_GEOMETRY_TORUS_MESH_H

#include "surface_mesh.h"

namespace vernon::geometry {

class TorusMeshCreator : public SurfaceMeshCreator {
public:
    TorusMeshCreator(float inner_radius = 0.4f, float outer_radius = 0.5f,
                     Eigen::Vector3f center = Eigen::Vector3f::Zero());

private:
    void buildMeshDesc(SurfaceMeshDescriptor *desc) override;

    Eigen::Vector3f center_;
    float inner_radius_;
    float outer_radius_;
    int latitude_level_;
    int longitude_level_;
};

} // namespace vernon::geometry

#endif
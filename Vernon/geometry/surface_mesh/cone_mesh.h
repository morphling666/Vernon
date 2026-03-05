#ifndef VERNON_GEOMETRY_CONE_MESH_H
#define VERNON_GEOMETRY_CONE_MESH_H

#include "surface_mesh.h"

namespace vernon::geometry {

class ConeMeshCreator : public SurfaceMeshCreator {
public:
    ConeMeshCreator(float radius = 2.0, float height = 1.0, const Eigen::Vector3f &origin = Eigen::Vector3f::Zero());

private:
    void buildMeshDesc(SurfaceMeshDescriptor *desc) override;

    Eigen::Vector3f origin_;
    float radius_;
    float height_;
    int latitude_level_{1};
    int longitude_level_{8};
};

} // namespace vernon::geometry

#endif
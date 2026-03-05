#ifndef VERNON_GEOMETRY_ARROW_MESH_H
#define VERNON_GEOMETRY_ARROW_MESH_H

#include "surface_mesh.h"

namespace vernon::geometry {

class ArrowMeshCreator : public SurfaceMeshCreator {
public:
    ArrowMeshCreator(float cylinder_length = 0.6, float cylinder_radius = 0.01, float cone_length = 0.2,
                     float cone_radius = 0.04);

private:
    void buildMeshDesc(SurfaceMeshDescriptor *desc) override;

    float cylinder_length_;
    float cylinder_radius_;
    float cone_length_;
    float cone_radius_;
    int latitude_level_{1};
    int longitude_level_{8};
};

class DoubleArrowMeshCreator : public SurfaceMeshCreator {
public:
    DoubleArrowMeshCreator(float cylinder_length = 0.6, float cylinder_radius = 0.01, float cone_length = 0.2,
                           float cone_radius = 0.04);

private:
    void buildMeshDesc(SurfaceMeshDescriptor *desc) override;

    float cylinder_length_;
    float cylinder_radius_;
    float cone_length_;
    float cone_radius_;
    int latitude_level_{1};
    int longitude_level_{8};
};

} // namespace vernon::geometry

#endif
#pragma once
#ifndef CYLINDER_H
#define CYLINDER_H

#include "mesh/polygon_mesh.h"

namespace Vernon {
namespace Geometry {

class Cylinder : public PolygonMesh {
public:
    Cylinder();
    Cylinder(float length, float radius, const Eigen::Vector3f &origin = Eigen::Vector3f::Zero());
    void constructMesh(const Eigen::Vector3f &origin);

protected:
    float length;
    float radius;
    int smooth_level;
    int latitude_level;
    int longitude_level;
};

} // namespace Geometry
} // namespace Vernon

#endif

#pragma once
#ifndef CYLINDER_H
#define CYLINDER_H

#include "mesh/polygon_mesh.h"

namespace Vernon {
namespace Geometry {

class Cylinder : public PolygonMesh {
public:
    Cylinder(Primitive *parent_ = nullptr);
    Cylinder(float length, float radius, const Eigen::Vector3f &origin = Eigen::Vector3f::Zero(),
             Primitive *parent_ = nullptr);
    void constructMesh(const Eigen::Vector3f &origin);

protected:
    float length;
    float radius;
    int smooth_level;
};

} // namespace Geometry
} // namespace Vernon

#endif

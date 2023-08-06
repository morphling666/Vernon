#pragma once
#ifndef CONE_H
#define CONE_H

#include "mesh/polygon_mesh.h"

namespace Vernon {
namespace Geometry {

class Cone : public PolygonMesh {
public:
    Cone(Utils::TransformTreeSystem<Primitive> *sys = nullptr);
    Cone(float length, float radius, const Eigen::Vector3f &origin = Eigen::Vector3f::Zero());
    void constructMesh(const Eigen::Vector3f &origin);

protected:
    float length;
    float radius;
    int latitude_level;
    int longitude_level;
};

} // namespace Geometry
} // namespace Vernon

#endif

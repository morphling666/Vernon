#pragma once
#ifndef CONE_H
#define CONE_H

#include "volume_mesh/polygon_mesh.h"

namespace vernon {
namespace geometry {

class Cone : public PolygonMesh {
public:
    Cone();
    Cone(float length, float radius, const Eigen::Vector3f &origin = Eigen::Vector3f::Zero());
    void constructMesh(const Eigen::Vector3f &origin);

protected:
    float length;
    float radius;
    int latitude_level;
    int longitude_level;
};

} // namespace geometry
} // namespace vernon

#endif

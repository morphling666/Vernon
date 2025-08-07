#ifndef ARROW_H
#define ARROW_H

#include "volume_mesh/polygon_mesh.h"

namespace vernon {
namespace geometry {

class Arrow : public PolygonMesh {
public:
    Arrow();
    Arrow(float cylinder_length, float cylinder_radius, float cone_length, float cone_radius);

protected:
    void constructMesh();
    float _cylinder_length;
    float _cylinder_radius;
    float _cone_length;
    float _cone_radius;
    int latitude_level;
    int longitude_level;
};

class DoubleArrow : public PolygonMesh {
public:
    DoubleArrow();
    DoubleArrow(float cylinder_length, float cylinder_radius, float cone_length, float cone_radius);

protected:
    void constructMesh();
    float _cylinder_length;
    float _cylinder_radius;
    float _cone_length;
    float _cone_radius;
    int latitude_level;
    int longitude_level;
};

} // namespace geometry
} // namespace vernon

#endif
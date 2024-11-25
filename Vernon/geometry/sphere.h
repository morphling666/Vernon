#ifndef SPHERE_H
#define SPHERE_H

#include <string>
#include <vector>

#include "common/implicit_surface.h"
#include "mesh/polygon_mesh.h"
namespace Vernon {
namespace Geometry {
class SphereSurface : public ImplicitSurface {
public:
    SphereSurface() { radius = 0.5f; }
    SphereSurface(float r) { radius = r; }
    float compute(const Eigen::Vector3f &v) {
        float value = pow(v.x(), 2) + pow(v.y(), 2) + pow(v.z(), 2) - radius * radius;
        return value;
    }
    ~SphereSurface() {}

private:
    float radius;
};

class SphereMesh : public PolygonMesh {
public:
    SphereMesh();
    SphereMesh(float r, Eigen::Vector3f origin = Eigen::Vector3f::Zero());
    void generateShpere();

private:
    Sphere3f _sphere;
    int latitude_level;
    int longitude_level;
    float radius;
};

} // namespace Geometry
} // namespace Vernon

#endif

#ifndef SPHERE_H
#define SPHERE_H

#include "mesh/triangle_mesh.h"
#include "utils/marching_cubes.h"
#include <string>
#include <vector>

namespace Vernon {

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

class Sphere : public PolygonMesh {
public:
    Sphere(Primitive *parent_ = nullptr);
    Sphere(float r, const Eigen::Vector3f &origin = Eigen::Vector3f::Zero(), Primitive *parent_ = nullptr);
    void generateShpere();
    ~Sphere() {}

private:
    int latitude_level;
    int longitude_level;
    float radius;
};

} // namespace Vernon

#endif

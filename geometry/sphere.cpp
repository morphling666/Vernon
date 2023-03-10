#include "sphere.h"
#include <fstream>
#include <iostream>
using namespace std;
using namespace Eigen;

namespace Vernon {

Sphere::Sphere() {
    centroid.setZero();
    radius = 0.6;
}

Sphere::Sphere(const Eigen::Vector3f &origin, float r) {
    centroid = origin;
    radius = r;
}

void Sphere::generateShpere() {
    unique_ptr<ImplicitSurface> sphere_surface = make_unique<SphereSurface>(radius);
    float epislon = 0.1;
    float min_x = centroid.x() - radius - epislon;
    float min_y = centroid.y() - radius - epislon;
    float min_z = centroid.z() - radius - epislon;

    float max_x = centroid.x() + radius + epislon;
    float max_y = centroid.y() + radius + epislon;
    float max_z = centroid.z() + radius + epislon;
    BoundBox3f region(Eigen::Vector3f(min_x, min_y, min_z), Eigen::Vector3f(max_x, max_y, max_z));

    generateImplicitSurface(region, 5, sphere_surface);
}

} // namespace Vernon

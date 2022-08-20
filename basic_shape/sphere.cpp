#include "sphere.h"
#include <fstream>
#include <iostream>
using namespace std;
using namespace Eigen;

namespace Vernon {

Sphere::Sphere() {
    coord.origin.setZero();
    radius = 0.6;
}

Sphere::Sphere(Eigen::Vector3f origin, float r) {
    coord.origin = origin;
    radius = r;
}

void Sphere::generateShpere() {
    SphereSurface *sphere_surface = new SphereSurface(radius);
    generateImplicitSurface(sphere_surface);
    delete sphere_surface;
}

}

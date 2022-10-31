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
    unique_ptr<ImplicitSurface> sphere_surface = make_unique<SphereSurface>(radius);
    float epislon = 0.1;
    float min_x = coord.origin.x() - radius - epislon;
    float min_y = coord.origin.y() - radius - epislon;
    float min_z = coord.origin.z() - radius - epislon;

    float max_x = coord.origin.x() + radius + epislon;
    float max_y = coord.origin.y() + radius + epislon;
    float max_z = coord.origin.z() + radius + epislon;
    BoundBox region(min_x, min_y, min_z, max_x, max_y, max_z);
    cout<<"region min"<<region.minVertex<<endl;
    cout<<"region max"<<region.maxVertex<<endl;
    generateImplicitSurface(region, 5, sphere_surface);
}

}

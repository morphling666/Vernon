#include "utils/spatial_hashing.h"
#include <iostream>

class Cube {
public:
    Cube(float h, float w, float d, const Eigen::Vector3f center = Eigen::Vector3f::Zero())
        : _height(h), _width(w), _depth(d), centroid(center) {
        sbb.radius() =
            std::sqrt((_height / 2) * (_height / 2) + (_width / 2) * (_width / 2) + (_depth / 2) * (_depth / 2));
        sbb.centroid = center;
        sbb.is_init = true;
        aabb.centroid = center;
        aabb.minVertex(0) = centroid(0) - _width / 2;
        aabb.minVertex(1) = centroid(1) - _height / 2;
        aabb.minVertex(2) = centroid(2) - _depth / 2;
        aabb.maxVertex(0) = centroid(0) + _width / 2;
        aabb.maxVertex(1) = centroid(1) + _height / 2;
        aabb.maxVertex(2) = centroid(2) + _depth / 2;
        aabb.is_init = true;
    }
    Vernon::Utils::SphereBoundBox3f aabb;
    Vernon::Utils::SphereBoundBox3f sbb;
    Eigen::Vector3f centroid;
    float _height, _width, _depth;
};

int main() {
    Vernon::SpatialHashing<float, Cube, 3> sph;
    std::vector<Cube *> cubes;
    cubes.emplace_back(new Cube(10, 10, 10));
    cubes.emplace_back(new Cube(8, 9, 6, Eigen::Vector3f(2, 2, 3)));
    sph.buildSptialHashing(cubes.begin(), cubes.end(), [](auto iter) { return *iter; });
    for (auto &p : sph.broadPhaseCollision()) {
        std::cout << "p1=" << p.first->centroid << std::endl;
        std::cout << "p2=" << p.second->centroid << std::endl;
    }
    for (int i = 0; i < cubes.size(); ++i)
        delete cubes[i];
    return 0;
}
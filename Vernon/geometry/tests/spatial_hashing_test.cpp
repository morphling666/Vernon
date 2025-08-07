#include "geometry/common/spatial_hashing.h"
#include <gtest/gtest.h>
#include <iostream>

using namespace vernon::geometry;

class DummyObject {
public:
    DummyObject() {}
    DummyObject(const Eigen::Vector3f &center, float radius) { bounds.emplace<SphereBound3f>(radius, center); }
    const Bounds3f &bound() const { return bounds; }
    SphereBound3f getSphereBound() const { return *bounds.get<SphereBound3f>(); }

private:
    Bounds3f bounds;
};

TEST(SpatialHashingTest, BroadPhaseDetection) {
    std::vector<DummyObject> objects;
    vernon::SpatialHashing3f<DummyObject> hashing;
    hashing.buildSptialHashing(objects.begin(), objects.end(), [](auto &obj) { return &obj; });
    hashing.broadPhaseCollisionDetection();
}
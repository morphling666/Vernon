#include "geometry/common/spatial_hashing.h"
#include <gtest/gtest.h>
#include <iostream>

using namespace Vernon::Geometry;

class DummyObject {
public:
    DummyObject() {}
    DummyObject(const Eigen::Vector3f &center, float radius) { bounds.emplaceBound<SphereBound3f>(center, radius); }
    template <typename BoundT> BoundT *getBound() { return bounds.getBound<BoundT>(); }

private:
    Bounds3f bounds;
};

TEST(SpatialHashingTest, BroadPhaseDetection) {
    std::vector<DummyObject> objects;
    Vernon::SpatialHashing3f<DummyObject> hashing;
    hashing.buildSptialHashing(objects.begin(), objects.end(), [](auto &obj) { return &obj; });
    hashing.broadPhaseCollisionDetection();
}
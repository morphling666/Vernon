#include "geometry/common/spatial_hashing.h"
#include <gtest/gtest.h>
#include <iostream>

using namespace vernon::geometry;

class DummyObject {
public:
    DummyObject() {}
    DummyObject(const Eigen::Vector3f &center, float radius) { bounds.emplace<SphereBound3f>(radius, center); }
    const Bounds3f &bound() const { return bounds; }

private:
    Bounds3f bounds;
};

TEST(SpatialHashingTest, BroadPhaseDetection) {
    std::vector<DummyObject> objects;
    vernon::SpatialHashing3f<DummyObject> hashing;
    hashing.buildSptialHashing(objects.begin(), objects.end(),
                               [](auto &obj) -> std::pair<DummyObject *, std::function<SphereBound3f()>> {
                                   auto get_sbb = [&obj]() { return *(obj.bound().template get<SphereBound3f>()); };
                                   return {&obj, get_sbb};
                               });
    hashing.broadPhaseCollisionDetection();
}
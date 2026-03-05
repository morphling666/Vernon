#include "geometry/common/spatial_hashing.h"
#include <gtest/gtest.h>
#include <vector>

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

TEST(SpatialHashingTest, BroadPhaseDetectionEmpty) {
    std::vector<DummyObject> objects;
    vernon::SpatialHashing3f<DummyObject> hashing;
    hashing.buildSptialHashing(objects.begin(), objects.end(), [](auto &obj) { return &obj; });
    auto pairs = hashing.broadPhaseCollisionDetection();
    EXPECT_TRUE(pairs.empty());
}

TEST(SpatialHashingTest, BroadPhaseDetectionSingleObject) {
    std::vector<DummyObject> objects;
    objects.emplace_back(Eigen::Vector3f(0, 0, 0), 1.f);
    vernon::SpatialHashing3f<DummyObject> hashing;
    hashing.buildSptialHashing(objects.begin(), objects.end(), [](auto &obj) { return &obj; });
    auto pairs = hashing.broadPhaseCollisionDetection();
    EXPECT_TRUE(pairs.empty());
}

TEST(SpatialHashingTest, BroadPhaseDetectionOverlappingPair) {
    std::vector<DummyObject> objects;
    objects.emplace_back(Eigen::Vector3f(0, 0, 0), 2.f);
    objects.emplace_back(Eigen::Vector3f(1, 0, 0), 2.f); // overlapping
    vernon::SpatialHashing3f<DummyObject> hashing;
    hashing.buildSptialHashing(objects.begin(), objects.end(), [](auto &obj) { return &obj; });
    auto pairs = hashing.broadPhaseCollisionDetection();
    EXPECT_EQ(pairs.size(), 1u);
}

TEST(SpatialHashingTest, BroadPhaseDetectionDisjointNoPair) {
    std::vector<DummyObject> objects;
    objects.emplace_back(Eigen::Vector3f(0, 0, 0), 0.5f);
    objects.emplace_back(Eigen::Vector3f(10, 10, 10), 0.5f); // far apart
    vernon::SpatialHashing3f<DummyObject> hashing;
    hashing.buildSptialHashing(objects.begin(), objects.end(), [](auto &obj) { return &obj; });
    auto pairs = hashing.broadPhaseCollisionDetection();
    EXPECT_TRUE(pairs.empty());
}

TEST(SpatialHashingTest, AddObjectThenBroadPhase) {
    std::vector<DummyObject> objects;
    objects.emplace_back(Eigen::Vector3f(0, 0, 0), 1.f);
    vernon::SpatialHashing3f<DummyObject> hashing;
    hashing.buildSptialHashing(objects.begin(), objects.end(), [](auto &obj) { return &obj; });
    DummyObject extra(Eigen::Vector3f(0.5f, 0, 0), 1.f);
    hashing.addObject(&extra);
    auto pairs = hashing.broadPhaseCollisionDetection();
    EXPECT_GE(pairs.size(), 1u);
}

TEST(SpatialHashingTest, RemoveObjectThenBroadPhase) {
    std::vector<DummyObject> objects;
    objects.emplace_back(Eigen::Vector3f(0, 0, 0), 1.f);
    objects.emplace_back(Eigen::Vector3f(1, 0, 0), 1.f);
    vernon::SpatialHashing3f<DummyObject> hashing;
    hashing.buildSptialHashing(objects.begin(), objects.end(), [](auto &obj) { return &obj; });
    auto pairs_before = hashing.broadPhaseCollisionDetection();
    hashing.removeObject(&objects[1]);
    auto pairs_after = hashing.broadPhaseCollisionDetection();
    EXPECT_GE(pairs_before.size(), 1u);
    EXPECT_TRUE(pairs_after.empty());
}
#include "geometry/common/capsule.h"
#include <gtest/gtest.h>
#include <iostream>

using namespace Vernon::Geometry;

TEST(ColliderTest, BoxColliderBasic) {
    // box-box test
    BoxCollider3f box1(Eigen::Vector3f(4, 4, 4));
    BoxCollider3f box2(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(1, 1, 1));
    CollisionResult3f box_box = box1.collisionDetection(box2);
    std::cout << "collision result=" << box_box.distance << std::endl;
    std::cout << "collision a=" << box_box.witness_a << std::endl;
    std::cout << "collision b=" << box_box.witness_b << std::endl;
    if (box_box.collision()) {
        std::cout << "collision penetration=" << box_box.contact->penetration << std::endl;
    }
    // box-sphere test
    SphereCollider3f sphere(2);
    CollisionResult3f box_sphere = box1.collisionDetection(sphere);
    std::cout << "collision result=" << box_sphere.distance << std::endl;
    std::cout << "collision a=" << box_sphere.witness_a << std::endl;
    std::cout << "collision b=" << box_sphere.witness_b << std::endl;
    if (box_sphere.collision()) {
        std::cout << "collision penetration=" << box_sphere.contact->penetration << std::endl;
    }
    // box-capsule test
    CapsuleCollider3f capsule(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0), 2);
    CollisionResult3f box_capsule = box1.collisionDetection(capsule);
    std::cout << "collision result=" << box_capsule.distance << std::endl;
    std::cout << "collision a=" << box_capsule.witness_a << std::endl;
    std::cout << "collision b=" << box_capsule.witness_b << std::endl;
    if (box_capsule.collision()) {
        std::cout << "collision penetration=" << box_capsule.contact->penetration << std::endl;
    }
}

TEST(ColliderTest, SphereColliderBasic) {
    // sphere-sphere test
    SphereCollider3f sphere1(2);
    SphereCollider3f sphere2(2, Eigen::Vector3f(1, 1, 1));

    CollisionResult3f sphere_sphere = sphere1.collisionDetection(sphere2);
    std::cout << "collision result=" << sphere_sphere.distance << std::endl;
    std::cout << "collision a=" << sphere_sphere.witness_a << std::endl;
    std::cout << "collision b=" << sphere_sphere.witness_b << std::endl;
    if (sphere_sphere.collision()) {
        std::cout << "collision penetration=" << sphere_sphere.contact->penetration << std::endl;
    }
    // sphere-box test
    BoxCollider3f box(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(1, 1, 1));
    CollisionResult3f sphere_box = sphere1.collisionDetection(box);
    std::cout << "collision result=" << sphere_box.distance << std::endl;
    std::cout << "collision a=" << sphere_box.witness_a << std::endl;
    std::cout << "collision b=" << sphere_box.witness_b << std::endl;
    if (sphere_box.collision()) {
        std::cout << "collision penetration=" << sphere_box.contact->penetration << std::endl;
    }
    // sphere-capsule test
    CapsuleCollider3f capsule(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0), 2);
    CollisionResult3f sphere_capsule = sphere1.collisionDetection(capsule);
    std::cout << "collision result=" << sphere_capsule.distance << std::endl;
    std::cout << "collision a=" << sphere_capsule.witness_a << std::endl;
    std::cout << "collision b=" << sphere_capsule.witness_b << std::endl;
    if (sphere_capsule.collision()) {
        std::cout << "collision penetration=" << sphere_capsule.contact->penetration << std::endl;
    }
}

TEST(ColliderTest, CapsuleColliderBasic) {
    // capsule-capsule test
    CapsuleCollider3f capsule1(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0), 2);
    CapsuleCollider3f capsule2(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(1, 1, 0), 2);

    CollisionResult3f capsule_capsule = capsule1.collisionDetection(capsule2);
    std::cout << "collision result=" << capsule_capsule.distance << std::endl;
    std::cout << "collision a=" << capsule_capsule.witness_a << std::endl;
    std::cout << "collision b=" << capsule_capsule.witness_b << std::endl;
    if (capsule_capsule.collision()) {
        std::cout << "collision penetration=" << capsule_capsule.contact->penetration << std::endl;
    }
    // capsule-box test
    BoxCollider3f box(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(1, 1, 1));
    CollisionResult3f capsule_box = capsule1.collisionDetection(box);
    std::cout << "collision result=" << capsule_box.distance << std::endl;
    std::cout << "collision a=" << capsule_box.witness_a << std::endl;
    std::cout << "collision b=" << capsule_box.witness_b << std::endl;
    if (capsule_box.collision()) {
        std::cout << "collision penetration=" << capsule_box.contact->penetration << std::endl;
    }
    // sphere-capsule test
    SphereCollider3f sphere(2);
    CollisionResult3f sphere_capsule = capsule1.collisionDetection(sphere);
    std::cout << "collision result=" << sphere_capsule.distance << std::endl;
    std::cout << "collision a=" << sphere_capsule.witness_a << std::endl;
    std::cout << "collision b=" << sphere_capsule.witness_b << std::endl;
    if (sphere_capsule.collision()) {
        std::cout << "collision penetration=" << sphere_capsule.contact->penetration << std::endl;
    }
}

TEST(ColliderTest, CollidersMixed) {
    Colliders3f colliders1;
    colliders1.addCollider<BoxCollider3f>(Eigen::Vector3f(4, 4, 4));
    colliders1.addCollider<SphereCollider3f>(2);
    auto cp = colliders1.addCollider<CapsuleCollider3f>(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0), 2);
    colliders1.removeCollider(cp);
    Colliders3f colliders2;
    colliders2.addCollider<BoxCollider3f>(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(1, 1, 1));
    colliders2.addCollider<SphereCollider3f>(2, Eigen::Vector3f(1, 1, 1));
    colliders2.addCollider<CapsuleCollider3f>(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(1, 1, 0), 2);
    for (auto &result : colliders1.collisionDetection(colliders2)) {
        std::cout << "collision result=" << result.distance << std::endl;
        std::cout << "collision a=" << result.witness_a << std::endl;
        std::cout << "collision b=" << result.witness_b << std::endl;
        if (result.collision()) {
            std::cout << "collision penetration=" << result.contact->penetration << std::endl;
        }
    }
}
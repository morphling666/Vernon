#include "geometry/geometry.hpp"

#include <gtest/gtest.h>
#include <iostream>

using namespace vernon::geometry;

void boxColliderCollisionCases() {
    // collision cases
    // box-box test
    BoxCollider3f box1(Eigen::Vector3f(4, 4, 4));
    BoxCollider3f box2(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(1, 1, 1));
    CollisionResult3f box_box = box1.collisionDetection(box2);
    EXPECT_EQ(box_box.collision(), true);
    EXPECT_FLOAT_EQ(box_box.distance, -3);
    EXPECT_FLOAT_EQ(box_box.contact->penetration, 3);
    // std::cout << "collision a=" << box_box.witness_a << std::endl;
    // std::cout << "collision b=" << box_box.witness_b << std::endl;
    // box-sphere test
    SphereCollider3f sphere(2, Eigen::Vector3f(-1.4, -1.5, -1.8));
    CollisionResult3f box_sphere = box1.collisionDetection(sphere);
    EXPECT_EQ(box_sphere.collision(), true);
    EXPECT_FLOAT_EQ(box_sphere.distance, -2.2);
    EXPECT_FLOAT_EQ(box_sphere.contact->penetration, 2.2);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(box_sphere.witness_a(i), Eigen::Vector3f(-1.4, -1.5, -2)(i));
        EXPECT_FLOAT_EQ(box_sphere.witness_b(i), Eigen::Vector3f(-1.4, -1.5, 0.2)(i));
        EXPECT_FLOAT_EQ(box_sphere.contact->normal(i), Eigen::Vector3f(0, 0, 1)(i));
    }
    // box-capsule test
    CapsuleCollider3f capsule(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(1, 1, 0), 2);
    CollisionResult3f box_capsule = box1.collisionDetection(capsule);
    EXPECT_EQ(box_capsule.collision(), true);
    EXPECT_FLOAT_EQ(box_capsule.distance, -3);
    EXPECT_FLOAT_EQ(box_capsule.contact->penetration, 3);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(box_capsule.witness_a(i), Eigen::Vector3f(2, 0, 0)(i));
        EXPECT_FLOAT_EQ(box_capsule.witness_b(i), Eigen::Vector3f(-1, 0, 0)(i));
        EXPECT_FLOAT_EQ(box_capsule.contact->normal(i), Eigen::Vector3f(-1, 0, 0)(i));
    }
    // test copy
    BoxCollider3f box_copy = box1;
    EXPECT_EQ(box_copy.center(), Eigen::Vector3f(0, 0, 0));
    EXPECT_EQ(box_copy.size(), Eigen::Vector3f(4, 4, 4));
    EXPECT_EQ(box_copy.orient(), Eigen::Matrix3f::Identity());
    EXPECT_EQ(box_copy.frame().worldOrigin(), Eigen::Vector3f(0, 0, 0));
    EXPECT_EQ(box_copy.frame().worldAxis(), Eigen::Matrix3f::Identity());
    // test move
    BoxCollider3f box_move = std::move(box_copy);
    EXPECT_EQ(box_move.center(), Eigen::Vector3f(0, 0, 0));
    EXPECT_EQ(box_move.size(), Eigen::Vector3f(4, 4, 4));
    EXPECT_EQ(box_move.orient(), Eigen::Matrix3f::Identity());
    EXPECT_EQ(box_move.frame().worldOrigin(), Eigen::Vector3f(0, 0, 0));
    EXPECT_EQ(box_move.frame().worldAxis(), Eigen::Matrix3f::Identity());
}

void boxColliderNonCollisionCases() {
    // non-collision cases
    // box-box test
    BoxCollider3f box1(Eigen::Vector3f(4, 4, 4));
    BoxCollider3f box2(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(5, 0, 0));
    CollisionResult3f box_box = box1.collisionDetection(box2);
    EXPECT_EQ(box_box.collision(), false);
    EXPECT_FLOAT_EQ(box_box.distance, 1);
    // box-sphere test
    SphereCollider3f sphere(2, Eigen::Vector3f(1.5, 6, 0));
    CollisionResult3f box_sphere = box1.collisionDetection(sphere);
    EXPECT_EQ(box_sphere.collision(), false);
    EXPECT_FLOAT_EQ(box_sphere.distance, 2);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(box_sphere.witness_a(i), Eigen::Vector3f(1.5, 2, 0)(i));
        EXPECT_FLOAT_EQ(box_sphere.witness_b(i), Eigen::Vector3f(1.5, 4, 0)(i));
    }
    // box-capsule test
    CapsuleCollider3f capsule(Eigen::Vector3f(5, 0, 0), Eigen::Vector3f(5, 1, 0), 2);
    CollisionResult3f box_capsule = box1.collisionDetection(capsule);
    EXPECT_EQ(box_capsule.collision(), false);
    EXPECT_FLOAT_EQ(box_capsule.distance, 1);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(box_capsule.witness_a(i), Eigen::Vector3f(2, 0, 0)(i));
        EXPECT_FLOAT_EQ(box_capsule.witness_b(i), Eigen::Vector3f(3, 0, 0)(i));
    }
}

TEST(ColliderTest, BoxCollider) {
    boxColliderCollisionCases();
    boxColliderNonCollisionCases();
}

void sphereColliderCollisionCases() {
    // collision cases
    // sphere-sphere test
    SphereCollider3f sphere1(2, Eigen::Vector3f(-1.4, -1.5, -1.8));
    SphereCollider3f sphere2(2, Eigen::Vector3f(1, -1.5, -1.8));

    CollisionResult3f sphere_sphere = sphere1.collisionDetection(sphere2);
    EXPECT_EQ(sphere_sphere.collision(), true);
    EXPECT_FLOAT_EQ(sphere_sphere.distance, -1.6);
    EXPECT_FLOAT_EQ(sphere_sphere.contact->penetration, 1.6);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sphere_sphere.witness_a(i), Eigen::Vector3f(0.6, -1.5, -1.8)(i));
        EXPECT_FLOAT_EQ(sphere_sphere.witness_b(i), Eigen::Vector3f(-1, -1.5, -1.8)(i));
        EXPECT_FLOAT_EQ(sphere_sphere.contact->normal(i), Eigen::Vector3f(-1, 0, 0)(i));
    }
    // sphere-box test
    BoxCollider3f box(Eigen::Vector3f(4, 4, 4));
    CollisionResult3f sphere_box = sphere1.collisionDetection(box);
    EXPECT_EQ(sphere_box.collision(), true);
    EXPECT_FLOAT_EQ(sphere_box.distance, -2.2);
    EXPECT_FLOAT_EQ(sphere_box.contact->penetration, 2.2);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sphere_box.witness_a(i), Eigen::Vector3f(-1.4, -1.5, 0.2)(i));
        EXPECT_FLOAT_EQ(sphere_box.witness_b(i), Eigen::Vector3f(-1.4, -1.5, -2)(i));
        EXPECT_FLOAT_EQ(sphere_box.contact->normal(i), Eigen::Vector3f(0, 0, -1)(i));
    }
    // sphere-capsule test
    CapsuleCollider3f capsule(Eigen::Vector3f(-1.2, -1.5, -2), Eigen::Vector3f(-1.2, -1.5, 0), 2);
    // CapsuleCollider3f capsule(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(1, 1, 0), 2);
    CollisionResult3f sphere_capsule = sphere1.collisionDetection(capsule);
    EXPECT_EQ(sphere_capsule.collision(), true);
    EXPECT_FLOAT_EQ(sphere_capsule.distance, -3.8);
    EXPECT_FLOAT_EQ(sphere_capsule.contact->penetration, 3.8);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sphere_capsule.witness_a(i), Eigen::Vector3f(0.6, -1.5, -1.8)(i));
        EXPECT_FLOAT_EQ(sphere_capsule.witness_b(i), Eigen::Vector3f(-3.2, -1.5, -1.8)(i));
        EXPECT_FLOAT_EQ(sphere_capsule.contact->normal(i), Eigen::Vector3f(-1, 0, 0)(i));
    }
}

void sphereColliderNonCollisionCases() {
    // non-collision cases
    // sphere-sphere test
    SphereCollider3f sphere1(2);
    SphereCollider3f sphere2(2, Eigen::Vector3f(5, 0, 0));

    CollisionResult3f sphere_sphere = sphere1.collisionDetection(sphere2);
    EXPECT_EQ(sphere_sphere.collision(), false);
    EXPECT_FLOAT_EQ(sphere_sphere.distance, 1);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sphere_sphere.witness_a(i), Eigen::Vector3f(2, 0, 0)(i));
        EXPECT_FLOAT_EQ(sphere_sphere.witness_b(i), Eigen::Vector3f(3, 0, 0)(i));
    }
    // sphere-box test
    BoxCollider3f box(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(5, 0, 0));
    CollisionResult3f sphere_box = sphere1.collisionDetection(box);
    EXPECT_EQ(sphere_box.collision(), false);
    EXPECT_FLOAT_EQ(sphere_box.distance, 1);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sphere_box.witness_a(i), Eigen::Vector3f(2, 0, 0)(i));
        EXPECT_FLOAT_EQ(sphere_box.witness_b(i), Eigen::Vector3f(3, 0, 0)(i));
    }
    // sphere-capsule test
    CapsuleCollider3f capsule(Eigen::Vector3f(-7, 0, -2), Eigen::Vector3f(-7, 0, 0), 2);
    // CapsuleCollider3f capsule(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(1, 1, 0), 2);
    CollisionResult3f sphere_capsule = sphere1.collisionDetection(capsule);
    EXPECT_EQ(sphere_capsule.collision(), false);
    EXPECT_FLOAT_EQ(sphere_capsule.distance, 3);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sphere_capsule.witness_a(i), Eigen::Vector3f(-2, 0, 0)(i));
        EXPECT_FLOAT_EQ(sphere_capsule.witness_b(i), Eigen::Vector3f(-5, 0, 0)(i));
    }
}

TEST(ColliderTest, SphereCollider) {
    sphereColliderCollisionCases();
    sphereColliderNonCollisionCases();
}

void capsuleColliderCollisionCases() {
    // collision case
    // capsule-capsule test
    CapsuleCollider3f capsule1(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0), 2);
    CapsuleCollider3f capsule2(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(1, 1, 0), 2);

    CollisionResult3f capsule_capsule = capsule1.collisionDetection(capsule2);
    EXPECT_EQ(capsule_capsule.collision(), true);
    EXPECT_FLOAT_EQ(capsule_capsule.distance, -3);
    EXPECT_FLOAT_EQ(capsule_capsule.contact->penetration, 3);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(capsule_capsule.witness_a(i), Eigen::Vector3f(2, 0, 0)(i));
        EXPECT_FLOAT_EQ(capsule_capsule.witness_b(i), Eigen::Vector3f(-1, 0, 0)(i));
        EXPECT_FLOAT_EQ(capsule_capsule.contact->normal(i), Eigen::Vector3f(-1, 0, 0)(i));
    }
    // capsule-box test
    BoxCollider3f box(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(1, 1, 1));
    CollisionResult3f capsule_box = capsule1.collisionDetection(box);
    EXPECT_EQ(capsule_box.collision(), true);
    EXPECT_FLOAT_EQ(capsule_box.distance, -3);
    EXPECT_FLOAT_EQ(capsule_box.contact->penetration, 3);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(capsule_box.witness_a(i), Eigen::Vector3f(2, 1, 0)(i));
        EXPECT_FLOAT_EQ(capsule_box.witness_b(i), Eigen::Vector3f(-1, 1, 0)(i));
        EXPECT_FLOAT_EQ(capsule_box.contact->normal(i), Eigen::Vector3f(-1, 0, 0)(i));
    }
    // sphere-capsule test
    SphereCollider3f sphere(2, Eigen::Vector3f(-1, 0, 0));
    CollisionResult3f capsule_sphere = capsule1.collisionDetection(sphere);
    EXPECT_EQ(capsule_sphere.collision(), true);
    EXPECT_FLOAT_EQ(capsule_sphere.distance, -3);
    EXPECT_FLOAT_EQ(capsule_sphere.contact->penetration, 3);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(capsule_sphere.witness_a(i), Eigen::Vector3f(-2, 0, 0)(i));
        EXPECT_FLOAT_EQ(capsule_sphere.witness_b(i), Eigen::Vector3f(1, 0, 0)(i));
        EXPECT_FLOAT_EQ(capsule_sphere.contact->normal(i), Eigen::Vector3f(1, 0, 0)(i));
    }
}

void capsuleColliderNonCollisionCases() {
    // non-collision cases
    // capsule-capsule test
    CapsuleCollider3f capsule1(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0), 2);
    CapsuleCollider3f capsule2(Eigen::Vector3f(5, 0, 0), Eigen::Vector3f(5, 1, 0), 2);

    CollisionResult3f capsule_capsule = capsule1.collisionDetection(capsule2);
    EXPECT_EQ(capsule_capsule.collision(), false);
    EXPECT_FLOAT_EQ(capsule_capsule.distance, 1);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(capsule_capsule.witness_a(i), Eigen::Vector3f(2, 0, 0)(i));
        EXPECT_FLOAT_EQ(capsule_capsule.witness_b(i), Eigen::Vector3f(3, 0, 0)(i));
    }
    // capsule-box test
    BoxCollider3f box(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(6, 1, 0));
    CollisionResult3f capsule_box = capsule1.collisionDetection(box);
    EXPECT_EQ(capsule_box.collision(), false);
    EXPECT_FLOAT_EQ(capsule_box.distance, 2);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(capsule_box.witness_a(i), Eigen::Vector3f(2, 1, 0)(i));
        EXPECT_FLOAT_EQ(capsule_box.witness_b(i), Eigen::Vector3f(4, 1, 0)(i));
    }
    // sphere-capsule test
    SphereCollider3f sphere(2, Eigen::Vector3f(5.4, 0.8, 0));
    CollisionResult3f capsule_sphere = capsule1.collisionDetection(sphere);
    EXPECT_EQ(capsule_sphere.collision(), false);
    EXPECT_FLOAT_EQ(capsule_sphere.distance, 1.4);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(capsule_sphere.witness_a(i), Eigen::Vector3f(2, 0.8, 0)(i));
        EXPECT_FLOAT_EQ(capsule_sphere.witness_b(i), Eigen::Vector3f(3.4, 0.8, 0)(i));
    }
}

TEST(ColliderTest, CapsuleCollider) {
    capsuleColliderCollisionCases();
    capsuleColliderNonCollisionCases();
}

TEST(ColliderTest, CollidersMixed) {
    // functional test
    Colliders3f colliders1;
    colliders1.addCollider<BoxCollider3f>(Eigen::Vector3f(4, 4, 4));
    colliders1.addCollider<SphereCollider3f>(2);
    CapsuleCollider3f *cp =
        colliders1.addCollider<CapsuleCollider3f>(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0), 2);
    colliders1.removeCollider(cp);
    Colliders3f colliders2;
    colliders2.addCollider<BoxCollider3f>(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(1, 1, 1));
    colliders2.addCollider<SphereCollider3f>(2, Eigen::Vector3f(1, 1, 1));
    colliders2.addCollider<CapsuleCollider3f>(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(1, 1, 0), 2);
    for (auto &result : colliders1.collisionDetection(colliders2)) {
        EXPECT_EQ(result.second.collision(), true);
    }
}
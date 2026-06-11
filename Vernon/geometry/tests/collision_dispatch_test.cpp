#include "geometry/collision/dispatcher.hpp"

#include <gtest/gtest.h>

using namespace vernon::geometry;
using Dispatcher = CollisionDispatcher<float, 3>;

void boxDispatchCollisionCases() {
    BoxCollider3f box1(Eigen::Vector3f(4, 4, 4));
    BoxCollider3f box2(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(1, 1, 1));
    CollisionResult3f box_box = Dispatcher::collisionDetection(box1, box2);
    EXPECT_EQ(box_box.collision(), true);
    EXPECT_FLOAT_EQ(box_box.distance, -3);
    EXPECT_FLOAT_EQ(box_box.contact->penetration, 3);

    SphereCollider3f sphere(2, Eigen::Vector3f(-1.4, -1.5, -1.8));
    CollisionResult3f box_sphere = Dispatcher::collisionDetection(box1, sphere);
    EXPECT_EQ(box_sphere.collision(), true);
    EXPECT_FLOAT_EQ(box_sphere.distance, -2.2);
    EXPECT_FLOAT_EQ(box_sphere.contact->penetration, 2.2);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(box_sphere.witness_a(i), Eigen::Vector3f(-1.4, -1.5, -2)(i));
        EXPECT_FLOAT_EQ(box_sphere.witness_b(i), Eigen::Vector3f(-1.4, -1.5, 0.2)(i));
        EXPECT_FLOAT_EQ(box_sphere.contact->normal(i), Eigen::Vector3f(0, 0, 1)(i));
    }

    CapsuleCollider3f capsule(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(1, 1, 0), 2);
    CollisionResult3f box_capsule = Dispatcher::collisionDetection(box1, capsule);
    EXPECT_EQ(box_capsule.collision(), true);
    EXPECT_FLOAT_EQ(box_capsule.distance, -3);
    EXPECT_FLOAT_EQ(box_capsule.contact->penetration, 3);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(box_capsule.witness_a(i), Eigen::Vector3f(2, 0, 0)(i));
        EXPECT_FLOAT_EQ(box_capsule.witness_b(i), Eigen::Vector3f(-1, 0, 0)(i));
        EXPECT_FLOAT_EQ(box_capsule.contact->normal(i), Eigen::Vector3f(-1, 0, 0)(i));
    }
}

void boxDispatchNonCollisionCases() {
    BoxCollider3f box1(Eigen::Vector3f(4, 4, 4));
    BoxCollider3f box2(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(5, 0, 0));
    CollisionResult3f box_box = Dispatcher::collisionDetection(box1, box2);
    EXPECT_EQ(box_box.collision(), false);
    EXPECT_FLOAT_EQ(box_box.distance, 1);

    SphereCollider3f sphere(2, Eigen::Vector3f(1.5, 6, 0));
    CollisionResult3f box_sphere = Dispatcher::collisionDetection(box1, sphere);
    EXPECT_EQ(box_sphere.collision(), false);
    EXPECT_FLOAT_EQ(box_sphere.distance, 2);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(box_sphere.witness_a(i), Eigen::Vector3f(1.5, 2, 0)(i));
        EXPECT_FLOAT_EQ(box_sphere.witness_b(i), Eigen::Vector3f(1.5, 4, 0)(i));
    }

    CapsuleCollider3f capsule(Eigen::Vector3f(5, 0, 0), Eigen::Vector3f(5, 1, 0), 2);
    CollisionResult3f box_capsule = Dispatcher::collisionDetection(box1, capsule);
    EXPECT_EQ(box_capsule.collision(), false);
    EXPECT_FLOAT_EQ(box_capsule.distance, 1);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(box_capsule.witness_a(i), Eigen::Vector3f(2, 0, 0)(i));
        EXPECT_FLOAT_EQ(box_capsule.witness_b(i), Eigen::Vector3f(3, 0, 0)(i));
    }
}

TEST(CollisionDispatchTest, BoxCollider) {
    boxDispatchCollisionCases();
    boxDispatchNonCollisionCases();
}

void sphereDispatchCollisionCases() {
    SphereCollider3f sphere1(2, Eigen::Vector3f(-1.4, -1.5, -1.8));
    SphereCollider3f sphere2(2, Eigen::Vector3f(1, -1.5, -1.8));

    CollisionResult3f sphere_sphere = Dispatcher::collisionDetection(sphere1, sphere2);
    EXPECT_EQ(sphere_sphere.collision(), true);
    EXPECT_FLOAT_EQ(sphere_sphere.distance, -1.6);
    EXPECT_FLOAT_EQ(sphere_sphere.contact->penetration, 1.6);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sphere_sphere.witness_a(i), Eigen::Vector3f(0.6, -1.5, -1.8)(i));
        EXPECT_FLOAT_EQ(sphere_sphere.witness_b(i), Eigen::Vector3f(-1, -1.5, -1.8)(i));
        EXPECT_FLOAT_EQ(sphere_sphere.contact->normal(i), Eigen::Vector3f(-1, 0, 0)(i));
    }

    BoxCollider3f box(Eigen::Vector3f(4, 4, 4));
    CollisionResult3f sphere_box = Dispatcher::collisionDetection(sphere1, box);
    EXPECT_EQ(sphere_box.collision(), true);
    EXPECT_FLOAT_EQ(sphere_box.distance, -2.2);
    EXPECT_FLOAT_EQ(sphere_box.contact->penetration, 2.2);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sphere_box.witness_a(i), Eigen::Vector3f(-1.4, -1.5, 0.2)(i));
        EXPECT_FLOAT_EQ(sphere_box.witness_b(i), Eigen::Vector3f(-1.4, -1.5, -2)(i));
        EXPECT_FLOAT_EQ(sphere_box.contact->normal(i), Eigen::Vector3f(0, 0, -1)(i));
    }

    CapsuleCollider3f capsule(Eigen::Vector3f(-1.2, -1.5, -2), Eigen::Vector3f(-1.2, -1.5, 0), 2);
    CollisionResult3f sphere_capsule = Dispatcher::collisionDetection(sphere1, capsule);
    EXPECT_EQ(sphere_capsule.collision(), true);
    EXPECT_FLOAT_EQ(sphere_capsule.distance, -3.8);
    EXPECT_FLOAT_EQ(sphere_capsule.contact->penetration, 3.8);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sphere_capsule.witness_a(i), Eigen::Vector3f(0.6, -1.5, -1.8)(i));
        EXPECT_FLOAT_EQ(sphere_capsule.witness_b(i), Eigen::Vector3f(-3.2, -1.5, -1.8)(i));
        EXPECT_FLOAT_EQ(sphere_capsule.contact->normal(i), Eigen::Vector3f(-1, 0, 0)(i));
    }
}

void sphereDispatchNonCollisionCases() {
    SphereCollider3f sphere1(2);
    SphereCollider3f sphere2(2, Eigen::Vector3f(5, 0, 0));

    CollisionResult3f sphere_sphere = Dispatcher::collisionDetection(sphere1, sphere2);
    EXPECT_EQ(sphere_sphere.collision(), false);
    EXPECT_FLOAT_EQ(sphere_sphere.distance, 1);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sphere_sphere.witness_a(i), Eigen::Vector3f(2, 0, 0)(i));
        EXPECT_FLOAT_EQ(sphere_sphere.witness_b(i), Eigen::Vector3f(3, 0, 0)(i));
    }

    BoxCollider3f box(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(5, 0, 0));
    CollisionResult3f sphere_box = Dispatcher::collisionDetection(sphere1, box);
    EXPECT_EQ(sphere_box.collision(), false);
    EXPECT_FLOAT_EQ(sphere_box.distance, 1);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sphere_box.witness_a(i), Eigen::Vector3f(2, 0, 0)(i));
        EXPECT_FLOAT_EQ(sphere_box.witness_b(i), Eigen::Vector3f(3, 0, 0)(i));
    }

    CapsuleCollider3f capsule(Eigen::Vector3f(-7, 0, -2), Eigen::Vector3f(-7, 0, 0), 2);
    CollisionResult3f sphere_capsule = Dispatcher::collisionDetection(sphere1, capsule);
    EXPECT_EQ(sphere_capsule.collision(), false);
    EXPECT_FLOAT_EQ(sphere_capsule.distance, 3);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sphere_capsule.witness_a(i), Eigen::Vector3f(-2, 0, 0)(i));
        EXPECT_FLOAT_EQ(sphere_capsule.witness_b(i), Eigen::Vector3f(-5, 0, 0)(i));
    }
}

TEST(CollisionDispatchTest, SphereCollider) {
    sphereDispatchCollisionCases();
    sphereDispatchNonCollisionCases();
}

void capsuleDispatchCollisionCases() {
    CapsuleCollider3f capsule1(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0), 2);
    CapsuleCollider3f capsule2(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(1, 1, 0), 2);

    CollisionResult3f capsule_capsule = Dispatcher::collisionDetection(capsule1, capsule2);
    EXPECT_EQ(capsule_capsule.collision(), true);
    EXPECT_FLOAT_EQ(capsule_capsule.distance, -3);
    EXPECT_FLOAT_EQ(capsule_capsule.contact->penetration, 3);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(capsule_capsule.witness_a(i), Eigen::Vector3f(2, 0, 0)(i));
        EXPECT_FLOAT_EQ(capsule_capsule.witness_b(i), Eigen::Vector3f(-1, 0, 0)(i));
        EXPECT_FLOAT_EQ(capsule_capsule.contact->normal(i), Eigen::Vector3f(-1, 0, 0)(i));
    }

    BoxCollider3f box(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(1, 1, 1));
    CollisionResult3f capsule_box = Dispatcher::collisionDetection(capsule1, box);
    EXPECT_EQ(capsule_box.collision(), true);
    EXPECT_FLOAT_EQ(capsule_box.distance, -3);
    EXPECT_FLOAT_EQ(capsule_box.contact->penetration, 3);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(capsule_box.witness_a(i), Eigen::Vector3f(2, 1, 0)(i));
        EXPECT_FLOAT_EQ(capsule_box.witness_b(i), Eigen::Vector3f(-1, 1, 0)(i));
        EXPECT_FLOAT_EQ(capsule_box.contact->normal(i), Eigen::Vector3f(-1, 0, 0)(i));
    }

    SphereCollider3f sphere(2, Eigen::Vector3f(-1, 0, 0));
    CollisionResult3f capsule_sphere = Dispatcher::collisionDetection(capsule1, sphere);
    EXPECT_EQ(capsule_sphere.collision(), true);
    EXPECT_FLOAT_EQ(capsule_sphere.distance, -3);
    EXPECT_FLOAT_EQ(capsule_sphere.contact->penetration, 3);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(capsule_sphere.witness_a(i), Eigen::Vector3f(-2, 0, 0)(i));
        EXPECT_FLOAT_EQ(capsule_sphere.witness_b(i), Eigen::Vector3f(1, 0, 0)(i));
        EXPECT_FLOAT_EQ(capsule_sphere.contact->normal(i), Eigen::Vector3f(1, 0, 0)(i));
    }
}

void capsuleDispatchNonCollisionCases() {
    CapsuleCollider3f capsule1(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0), 2);
    CapsuleCollider3f capsule2(Eigen::Vector3f(5, 0, 0), Eigen::Vector3f(5, 1, 0), 2);

    CollisionResult3f capsule_capsule = Dispatcher::collisionDetection(capsule1, capsule2);
    EXPECT_EQ(capsule_capsule.collision(), false);
    EXPECT_FLOAT_EQ(capsule_capsule.distance, 1);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(capsule_capsule.witness_a(i), Eigen::Vector3f(2, 0, 0)(i));
        EXPECT_FLOAT_EQ(capsule_capsule.witness_b(i), Eigen::Vector3f(3, 0, 0)(i));
    }

    BoxCollider3f box(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(6, 1, 0));
    CollisionResult3f capsule_box = Dispatcher::collisionDetection(capsule1, box);
    EXPECT_EQ(capsule_box.collision(), false);
    EXPECT_FLOAT_EQ(capsule_box.distance, 2);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(capsule_box.witness_a(i), Eigen::Vector3f(2, 1, 0)(i));
        EXPECT_FLOAT_EQ(capsule_box.witness_b(i), Eigen::Vector3f(4, 1, 0)(i));
    }

    SphereCollider3f sphere(2, Eigen::Vector3f(5.4, 0.8, 0));
    CollisionResult3f capsule_sphere = Dispatcher::collisionDetection(capsule1, sphere);
    EXPECT_EQ(capsule_sphere.collision(), false);
    EXPECT_FLOAT_EQ(capsule_sphere.distance, 1.4);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(capsule_sphere.witness_a(i), Eigen::Vector3f(2, 0.8, 0)(i));
        EXPECT_FLOAT_EQ(capsule_sphere.witness_b(i), Eigen::Vector3f(3.4, 0.8, 0)(i));
    }
}

TEST(CollisionDispatchTest, CapsuleCollider) {
    capsuleDispatchCollisionCases();
    capsuleDispatchNonCollisionCases();
}

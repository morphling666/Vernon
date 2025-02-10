#include "physics_engine/rigid_body.h"
#include "scene/object.h"
#include <gtest/gtest.h>
using namespace Vernon;
using namespace Vernon::PhysicsEngine;

TEST(RigidBodyTest, FixedBase) {
    auto ball = std::make_unique<Object>("ball");
    RigidBody *rigid_body = ball->setPhysicsMaterial<RigidBody>(ball.get());
    rigid_body->setInertia(Eigen::Matrix3d::Zero());
    rigid_body->setMass(10);
    MotionVectord velocity(MotionVectord::Zero());
    Eigen::Vector<double, 7> config(Eigen::Vector<double, 7>::Zero());
    config(0) = std::cos(PI / 6);
    config(1) = 0.5;
    config(2) = 0;
    config(3) = 0;
    rigid_body->updateConfiguration(velocity, config);
    rigid_body->updateCurrentState();
}

#include "physics_engine/particle.h"
#include "scene/object.h"
#include <gtest/gtest.h>
using namespace Vernon;
using namespace Vernon::PhysicsEngine;

TEST(ParticleTest, FixedBase) {
    auto ball = std::make_unique<Object>("ball");
    Particle *particle = ball->setPhysicsMaterial<Particle>(ball.get());
    particle->setMass(10);
    Eigen::Vector3d velocity(Eigen::Vector3d::Zero());
    Eigen::Vector3d config(Eigen::Vector3d::Zero());
    particle->addForce(Eigen::Vector3d(2, 1, 1));
    particle->updateConfiguration(velocity, config);
    particle->updateCurrentState();
}

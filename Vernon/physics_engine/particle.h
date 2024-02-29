#ifndef PARTICLE_H
#define PARTICLE_H

#include <eigen3/Eigen/Eigen>

#include "physics_material.h"

namespace Vernon {
namespace PhysicsEngine {

class Particle : public PhysicsMaterial {
public:
    Particle();
    std::shared_ptr<PhysicsMaterial> clone() const override { return std::make_shared<Particle>(*this); }
    void update(float delta_t) override;
    float mass() const { return _mass; }
    float &mass() { return _mass; }
    void addForce(const Eigen::Vector3f &force) { _force += force; }
    void setForce(const Eigen::Vector3f &force) { _force = force; }

protected:
    float _mass;
    Eigen::Vector3f _position;
    Eigen::Vector3f _velocity;
    Eigen::Vector3f _accelerate;
    Eigen::Vector3f _force;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif
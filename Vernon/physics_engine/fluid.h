#ifndef FLUID_H
#define FLUID_H

#include "geometry/mesh/mesh.h"
#include "geometry/object.h"
#include "physics_material.h"

namespace Vernon {
namespace PhysicsEngine {

enum FluidSolver { SHALLOW_WAVE, SPH };

class Fluid : public PhysicsMaterial {
public:
    Fluid();
    std::shared_ptr<PhysicsMaterial> clone() const override { return std::make_shared<Fluid>(*this); }
    void prepare() override;
    void reset() override;
    void update(float delta_t) override;
    void postprocessStatus();
    void collide(const CollisionEvent &event, PhysicsMaterial &physics_material) override;
    void collide(const CollisionEvent &event, RigidBody &rigid_body) override;
    void collide(const CollisionEvent &event, Cloth &cloth) override;
    ~Fluid() {}

protected:
    void ShallowWaveSolver(float delta_t);
    void PCGSolver(Eigen::MatrixXf &b, std::vector<std::vector<bool>> &tags);
    FluidSolver solver_type;
    std::vector<std::vector<float>> height;
    std::vector<std::vector<float>> old_height;
    std::vector<std::vector<float>> new_height;
    std::unordered_map<int, Eigen::Vector3f> particle;
    std::unordered_map<int, Eigen::Vector3f> init_particle;
    std::vector<std::vector<float>> velocity;
    size_t M;
    size_t N;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif

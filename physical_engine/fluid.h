#ifndef FLUID_H
#define FLUID_H

#include "geometry/mesh/mesh.h"
#include "geometry/object.h"
#include "physical_element.h"

namespace Vernon {

enum FluidSolver { SHALLOW_WAVE, SPH };

class Plane;

class Fluid : public PhysicalElement {
public:
    Fluid(BoundBoxType type = AXIS_ALIGNED_BOX);
    Fluid(Object *o, FluidSolver st = SHALLOW_WAVE);
    void initStatus();
    void resetStatus();
    void preprocessStatus(float delta_t);
    void ShallowWaveSolver(float delta_t);
    void collisionHandle(std::shared_ptr<PhysicalElement> &pe, float delta_t);
    void postprocessStatus();
    void PCGSolver(Eigen::MatrixXf &b, std::vector<std::vector<bool>> &tags);
    ~Fluid() {}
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

} // namespace Vernon

#endif

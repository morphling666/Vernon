#ifndef FLUID_H
#define FLUID_H

#include "basic_shape/object.h"
#include "physical_element.h"
#include "basic_shape/mesh/mesh.h"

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
    void collisionHandle(PhysicalElement *pe, float delta_t);
    void postprocessStatus();
    void PCGSolver(Eigen::MatrixXf &b, std::vector<std::vector<bool>> &tags);
    ~Fluid() {}
    Plane *obj;
    FluidSolver solver_type;
    std::vector<std::vector<float>> height;
    std::vector<std::vector<float>> old_height;
    std::vector<std::vector<float>> new_height;
    std::vector<Eigen::Vector3f> particle;
    std::vector<Eigen::Vector3f> init_particle;
    std::vector<std::vector<float>> velocity;
    size_t M;
    size_t N;
};

}

#endif

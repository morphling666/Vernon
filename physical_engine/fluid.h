#ifndef FLUID_H
#define FLUID_H

#include "basic_shape/plane.h"

enum FluidSolver {SHALLOW_WAVE, SPH};

class Fluid: public PhysicalElement {
public:
    Fluid();
    Fluid(Object *o, FluidSolver st = SHALLOW_WAVE);
    void initStatus();
    void resetStatus();
    void preprocessStatus(float delta_t);
    void ShallowWaveSolver(float delta_t);
    void collisionHandle(PhysicalElement *pe, float delta_t);
    void postprocessStatus();
    ~Fluid() {}
    Plane *obj;
    FluidSolver solver_type;
    std::vector<float> height;
    std::vector<Eigen::Vector3f> particle;
    std::vector<Eigen::Vector3f> init_particle;
    std::vector<Eigen::Vector3f> velocity;
    size_t M;
    size_t N;
};

#endif

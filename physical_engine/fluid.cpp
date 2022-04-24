#include "fluid.h"
using namespace std;
using namespace Eigen;

Fluid::Fluid() {
    trait = FLUID;
}

Fluid::Fluid(Object *o, FluidSolver st) {
    solver_type = st;
    trait = FLUID;
    if(o->trait != PLANE) {
        cerr << "Object should be plane" <<endl;
        return;
    }
    obj = dynamic_cast<Plane *>(o);
}

void Fluid::initStatus() {

}

void Fluid::resetStatus() {

}

void Fluid::preprocessStatus(float delta_t) {
    switch(solver_type) {
    case SHALLOW_WAVE:
        ShallowWaveSolver(delta_t);
        break;
    case SPH:
    default:
        throw std::runtime_error("Unsupported simlation model");
    }
}

void Fluid::ShallowWaveSolver(float delta_t) {

}

void Fluid::collisionHandle(PhysicalElement *pe, float delta_t) {

}

void Fluid::postprocessStatus() {

}

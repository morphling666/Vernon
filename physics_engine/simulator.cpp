#include "simulator.h"
#include "scene.h"
#include <chrono>

namespace Vernon {
namespace PhysicsEngine {

void PhysicsSimulator::setScene(Scene *sc) {
    scene = sc;
    multibody = scene->robot->getMulltibody();
    // sph.buildSptialHashing(multibody->skeleton()->getLinks().begin(),
    //     multibody->skeleton()->getLinks().end(),[](auto iter) {
    //     return iter->second;
    // });
}

void PhysicsSimulator::advance(float total_time) {
    float ts = 0;
    while (ts < total_time) {
        auto prev = std::chrono::steady_clock::now();
        update();
        auto after = std::chrono::steady_clock::now();
        auto ms_prev = std::chrono::duration_cast<std::chrono::milliseconds>(prev.time_since_epoch());
        auto ms_after = std::chrono::duration_cast<std::chrono::milliseconds>(after.time_since_epoch());
        while (ms_after.count() - ms_prev.count() < _time_step) {
            after = std::chrono::steady_clock::now();
            ms_after = std::chrono::duration_cast<std::chrono::milliseconds>(after.time_since_epoch());
        }
        ts += _time_step;
    }
}

void PhysicsSimulator::handleCollision() {}

void PhysicsSimulator::update() { multibody->step(_time_step / 1000.0); }

} // namespace PhysicsEngine
} // namespace Vernon
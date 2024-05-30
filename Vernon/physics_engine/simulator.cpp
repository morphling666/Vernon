#include "simulator.h"
#include "particle.h"
#include "rigid_body.h"
#include "scene/scene.h"
#include <chrono>

namespace Vernon {
namespace PhysicsEngine {

void PhysicsSimulator::setScene(Scene *sc) { scene = sc; }

void PhysicsSimulator::addMultibody(MultiBody *multibody) { multibodys.emplace_back(multibody); }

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

// void PhysicsSimulator::addEntity(ECS::Entity entity) { entities.insert(entity); }

// void PhysicsSimulator::removeEntity(ECS::Entity entity) { entities.erase(entity); }

void PhysicsSimulator::collisionDetection() {}

void PhysicsSimulator::collisionResponse(CollisionEvent &event) {}

void PhysicsSimulator::update() {
    _time_step = 10.0;
    for (auto &multibody : multibodys)
        multibody->step(_time_step / 1000.0);
    // ECS::EntityManager *manager = World::currentWorld()->manager();
    // collisionDetection();
    // while (!collision_events.empty()) {
    //     CollisionEvent &event = collision_events.front();
    //     collisionResponse(event);
    // }
    // _time_stamp += _time_step;
    // manager->hasAnyComponent<Particle, RigidBody>(entities.begin(), entities.end(), [this, manager](ECS::Entity
    // entity) {
    //     if (manager->hasComponent<Particle>(entity)) {
    //         manager->getComponent<Particle>(entity).step(_time_step / 1000.0);
    //     } else if (manager->hasComponent<RigidBody>(entity)) {
    //         manager->getComponent<RigidBody>(entity).preprocessStatus(_time_step / 1000.0);
    //     }
    // });
}

} // namespace PhysicsEngine
} // namespace Vernon
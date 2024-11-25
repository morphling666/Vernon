#include "simulator.h"
#include "particle.h"
#include "rigid_body.h"
#include "scene/scene.h"
#include <chrono>

namespace Vernon {
namespace PhysicsEngine {

void SimulationCluster::addObject(Object *object) {}

void SimulationCluster::step(double delta_t) {}

void PhysicsSimulator::bindScene(Scene *scene) {
    for (auto &object : scene->getObjects()) {
        addObject(object.get());
    }
    // TODO: connect scene AddObjectEvent to add object to simulator
    // connect<AddObjectEvent>(scene, this, [](const AddObjectEvent &event) {
    //     addObject(event.objects);
    // });
}

void PhysicsSimulator::unbindScene(Scene *scene) {
    // for (auto &object: scene->getObjects()) {
    //     removeObject(object.get());
    // }
    // TODO: connect scene RemoveObjectEvent to remove object to simulator
    // connect<RemoveObjectEvent>(scene, this, [](const RemoveObjectEvent &event) {
    //     removeObject(event.objects);
    // });
}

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

void PhysicsSimulator::addObject(Object *object) {}

void PhysicsSimulator::collisionDetection() {
    broadPhase();
    narrowPhase();
}

void PhysicsSimulator::broadPhase() {}

void PhysicsSimulator::narrowPhase() {
    std::vector<std::pair<Object *, Object *>> pentential_pairs;
    // SimulationCluster cluster;
    std::vector<std::unordered_set<Object *>> clusters;
    for (auto &ab : pentential_pairs) {
        std::vector<Geometry::CollisionResult3f> results =
            ab.first->colliders().collisionDetection(ab.second->colliders());
        for (auto &result : results) {
            if (result.collision()) {
                bool find_cluster = false;
                for (auto &cluster : clusters) {
                    if (cluster.count(ab.first) || cluster.count(ab.second)) {
                        cluster.insert(ab.first);
                        cluster.insert(ab.second);
                        find_cluster = true;
                    }
                }
                if (!find_cluster) {
                    // create new cluster
                    auto &cluster = clusters.emplace_back(std::unordered_set<Object *>());
                    cluster.insert(ab.first);
                    cluster.insert(ab.second);
                }
            }
        }
    }
}

void PhysicsSimulator::step() {
    for (auto &cluster : clusters) {
        cluster.step(_time_step / 1000.0);
    }
}

void PhysicsSimulator::update() {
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
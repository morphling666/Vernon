#include "collision_system.h"
#include "scene.h"

namespace vernon {

void CollisionSystem::bindScene(Scene *scene) {
    for (auto &object : scene->getObjects()) {
        addObject(object.get());
    }
}

void CollisionSystem::unbindScene(Scene *scene) {
    for (auto &object : scene->getObjects()) {
        removeObject(object.get());
    }
}

bool CollisionSystem::addObject(Object *object) {
    // promise no dup objects and object must be collidable
    if (object->collidable() && !objects_.count(object)) {
        /// TODO: use dummpy bound as sbb
        spatial_hashing_.addObject(object, []() { return SphereBound3f(); });
        objects_[object].insert(object);
        return true;
    }
    return false;
}

void CollisionSystem::removeObject(Object *object) {
    if (objects_.count(object)) {
        objects_.erase(object);
        spatial_hashing_.removeObject(object);
    }
}

std::vector<ObjectCollision> CollisionSystem::collisionDetection() { return narrowPhase(broadPhase()); }

std::vector<CollisionSystem::PotentialPair> CollisionSystem::broadPhase() {
    return spatial_hashing_.broadPhaseCollisionDetection();
}

std::vector<ObjectCollision> CollisionSystem::narrowPhase(const std::vector<PotentialPair> &potential_pairs) {
    std::vector<ObjectCollision> results;
    for (auto &ab : potential_pairs) {
        // collision from A to B
        // utils::println("potential pair=({}, {})", ab.first->name(), ab.second->name());
        for (auto &left : objects_[ab.first]) {
            for (auto &right : objects_[ab.second]) {
                ObjectCollision collision;
                for (auto &res : left->colliders().collisionDetection(right->colliders())) {
                    if (res.second.collision()) {
                        collision.obj_a = ab.first;
                        collision.obj_b = ab.second;
                        collision.sub_obj_a = left;
                        collision.sub_obj_b = right;
                        collision.results.emplace_back(res);
                    }
                }
                if (collision.results.size()) {
                    results.emplace_back(collision);
                }
            }
        }
    }
    return results;
}

} // namespace vernon
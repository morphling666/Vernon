#include "collision_system.h"
#include "scene.h"

namespace vernon {

void CollisionSystem::bindScene(Scene *scene) {
    for (auto &group : scene->getObjectGroups()) {
        addObjectGroup(group.get());
    }
    for (auto &object : scene->getObjects()) {
        addObject(object.get());
    }
}

void CollisionSystem::unbindScene(Scene *scene) {
    for (auto &group : scene->getObjectGroups()) {
        removeObjectGroup(group.get());
    }
    for (auto &object : scene->getObjects()) {
        removeObject(object.get());
    }
}

bool CollisionSystem::addObject(Object *object) {
    // promise no dup objects and object must be collidable
    if (object->collidable() && !objects.count(object) && !obj_in_groups.count(object)) {
        spatial_hashing.addObject(object);
        objects[object].insert(object);
        connect<Object::UpdateEvent>(
            object, this, [object, this](const Object::UpdateEvent &event) { spatial_hashing.updateObject(object); });
        return true;
    }
    return false;
}

void CollisionSystem::removeObject(Object *object) {
    if (objects.count(object)) {
        objects.erase(object);
        spatial_hashing.removeObject(object);
        disconnect<Object::UpdateEvent>(object, this);
    }
}

bool CollisionSystem::addObjectGroup(ObjectGroup *object_group) {
    if (object_group->collidable() && !objects.count(object_group)) {
        spatial_hashing.addObject(object_group);
        for (auto &object : object_group->objects()) {
            if (object->collidable()) {
                if (obj_in_groups.count(object.get())) {
                    // if some objects already in group, remove from spatial hasing
                    spatial_hashing.removeObject(object.get());
                    objects.erase(object.get());
                }
                // record objects in group
                obj_in_groups[object.get()] = object_group;

                objects[object_group].insert(object.get());
            }
        }
        connect<ObjectGroup::UpdateEvent>(object_group, this,
                                          [object_group, this](const ObjectGroup::UpdateEvent &event) {
                                              spatial_hashing.updateObject(object_group);
                                          });
        return true;
    }
    return false;
}

void CollisionSystem::removeObjectGroup(ObjectGroup *object_group) {
    if (objects.count(object_group)) {
        for (auto &object : object_group->objects()) {
            // record objects in group
            obj_in_groups.erase(object.get());
        }
        objects.erase(object_group);
        spatial_hashing.removeObject(object_group);
        disconnect<ObjectGroup::UpdateEvent>(object_group, this);
    }
}

std::vector<ObjectCollision> CollisionSystem::collisionDetection() { return narrowPhase(broadPhase()); }

std::vector<CollisionSystem::PotentialPair> CollisionSystem::broadPhase() {
    return spatial_hashing.broadPhaseCollisionDetection();
}

std::vector<ObjectCollision> CollisionSystem::narrowPhase(const std::vector<PotentialPair> &potential_pairs) {
    std::vector<ObjectCollision> results;
    for (auto &ab : potential_pairs) {
        // collision from A to B
        // utils::println("potential pair=({}, {})", ab.first->name(), ab.second->name());
        for (auto &left : objects[ab.first]) {
            for (auto &right : objects[ab.second]) {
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
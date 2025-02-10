#ifndef COLLISION_SYSTEM_H
#define COLLISION_SYSTEM_H

#include "geometry/common/collider.hpp"
#include "geometry/common/spatial_hashing.h"
#include "object.h"

namespace Vernon {

struct ObjectCollision {
    // object group or object
    Geometry::Primitive *obj_a{nullptr};
    Geometry::Primitive *obj_b{nullptr};
    // objects in object group
    Object *sub_obj_a{nullptr};
    Object *sub_obj_b{nullptr};
    std::vector<std::pair<Geometry::ColliderPair3f, Geometry::CollisionResult3f>> results;
};

class CollisionSystem : public Utils::EventBundle {
public:
    using PotentialPair = std::pair<Geometry::Primitive *, Geometry::Primitive *>;
    void bindScene(Scene *scene);
    void unbindScene(Scene *scene);
    bool addObject(Object *object);
    void removeObject(Object *object);
    bool addObjectGroup(ObjectGroup *object_group);
    void removeObjectGroup(ObjectGroup *object_group);
    std::vector<ObjectCollision> collisionDetection();
    std::unordered_map<Geometry::Primitive *, std::unordered_set<Object *>> getObjects() { return objects; }

private:
    std::vector<PotentialPair> broadPhase();
    std::vector<ObjectCollision> narrowPhase(const std::vector<PotentialPair> &potential_pairs);
    // to support both Object and ObjectGroup, use Primitive as type
    SpatialHashing3f<Geometry::Primitive> spatial_hashing;
    // ObjectGroup will have multiple Object inside
    std::unordered_map<Geometry::Primitive *, std::unordered_set<Object *>> objects;

    std::unordered_map<Object *, ObjectGroup *> obj_in_groups;
};

} // namespace Vernon

#endif
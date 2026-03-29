#ifndef COLLISION_SYSTEM_H
#define COLLISION_SYSTEM_H

#include "geometry/common/collider.hpp"
#include "geometry/common/spatial_hashing.h"
#include "object.h"

namespace vernon {

class Scene;

struct ObjectCollision {
    // object group or object
    Primitive3f *obj_a{nullptr};
    Primitive3f *obj_b{nullptr};
    // objects in object group
    Object *sub_obj_a{nullptr};
    Object *sub_obj_b{nullptr};
    std::vector<std::pair<ColliderPair3f, geometry::CollisionResult3f>> results;
};

class CollisionSystem : public utils::EventBundle {
public:
    using PotentialPair = std::pair<Primitive3f *, Primitive3f *>;
    void bindScene(Scene *scene);
    void unbindScene(Scene *scene);
    bool addObject(Object *object);
    void removeObject(Object *object);

    std::vector<ObjectCollision> collisionDetection();
    std::unordered_map<Primitive3f *, std::unordered_set<Object *>> getObjects() { return objects_; }

private:
    std::vector<PotentialPair> broadPhase();
    std::vector<ObjectCollision> narrowPhase(const std::vector<PotentialPair> &potential_pairs);
    // to support both Object and ObjectGroup, use Primitive as type
    SpatialHashing3f<Primitive3f> spatial_hashing_;
    // ObjectGroup will have multiple Object inside
    std::unordered_map<Primitive3f *, std::unordered_set<Object *>> objects_;
};

} // namespace vernon

#endif
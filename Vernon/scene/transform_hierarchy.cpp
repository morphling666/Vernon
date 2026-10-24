#include "scene/transform_hierarchy.h"

#include <unordered_set>
#include <vector>

namespace vernon {

using world::Entity;

void ParentFromLocal::detach(const world::World &world, Entity) {
    if (const auto world_from_parent = world.get<WorldFromLocal>(parent)) {
        transform = utils::compose(world_from_parent->get().transform, transform);
    }
    parent = Entity{};
}

TransformHierarchy::TransformHierarchy(world::World &world) : locals_(world.cursor<ParentFromLocal>()) {}

void TransformHierarchy::update(Context &context) {
    const world::Changes locals = context.changes(locals_);
    std::vector<Entity> dirty;
    std::unordered_set<Entity> dirty_set;
    for (const auto *list : {&locals.removed, &locals.added, &locals.changed}) {
        for (const Entity entity : *list) {
            if (context.alive(entity) && dirty_set.insert(entity).second) {
                dirty.push_back(entity);
            }
        }
    }
    for (const Entity entity : dirty) {
        // An entity below another dirty one is recomputed with it, after its parent.
        bool below_dirty = false;
        for (auto local = context.get<ParentFromLocal>(entity); local && !below_dirty;
             local = context.get<ParentFromLocal>(local->get().parent)) {
            below_dirty = dirty_set.count(local->get().parent) != 0;
        }
        if (!below_dirty) {
            recompute(context, entity, worldFromParent(context, entity));
        }
    }
}

void TransformHierarchy::recompute(Context &context, Entity entity, const Option<SpaceTransform> &world_from_parent) {
    Option<SpaceTransform> world_from_local;
    const auto local = context.get<ParentFromLocal>(entity);
    if (local && world_from_parent) {
        world_from_local = utils::compose(*world_from_parent, local->get().transform);
        context.set(entity, WorldFromLocal{*world_from_local}).expect("a placed entity is alive");
    } else {
        context.remove<WorldFromLocal>(entity).expect("a recomputed entity is alive");
    }
    for (const Entity child : context.sources<ParentFromLocal>(entity)) {
        recompute(context, child, world_from_local);
    }
}

Option<SpaceTransform> TransformHierarchy::worldFromParent(const Context &context, Entity entity) {
    const auto local = context.get<ParentFromLocal>(entity);
    if (!local || !local->get().parent.valid()) {
        return SpaceTransform{};
    }
    if (const auto world_from_parent = context.get<WorldFromLocal>(local->get().parent)) {
        return world_from_parent->get().transform;
    }
    return none;
}

Option<SpaceTransform> destinationFromSource(world::Access<world::Reads<const WorldFromLocal>> world,
                                             Entity destination, Entity source) {
    const auto world_from_destination = world.get<WorldFromLocal>(destination);
    const auto world_from_source = world.get<WorldFromLocal>(source);
    if (!world_from_destination || !world_from_source) {
        return none;
    }
    return utils::compose(utils::inverse(world_from_destination->get().transform), world_from_source->get().transform);
}

} // namespace vernon

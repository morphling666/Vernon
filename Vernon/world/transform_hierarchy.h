#ifndef VERNON_SCENE_TRANSFORM_HIERARCHY_H
#define VERNON_SCENE_TRANSFORM_HIERARCHY_H

#include "utils/typed_transform.hpp"
#include "world/derivation.h"
#include "world/world.h"

#include <string_view>

namespace vernon {

/// A transform between two spaces, of the narrowest kind representing it: composing rigid transforms stays rigid.
/// Mirrors are vector-scale or affine transforms, never rigid or similarity ones.
using SpaceTransform = utils::TransformVariant<f64, 3>;

/// Maps the entity's local space to world space, derived by `TransformHierarchy`.
struct WorldFromLocal {
    static constexpr bool derived = true;

    SpaceTransform transform;
};

/// Maps the entity's local space to its spatial parent's local space, or to world space while `parent` is null. The
/// spatial parent is where the entity sits, not what owns it (`world::OwnedBy`): destroying the parent leaves the
/// entity in world space, where its parent last placed it.
struct ParentFromLocal {
    static constexpr std::string_view type_name = "vernon:ParentFromLocal";
    static constexpr world::RelationPolicy policy = world::RelationPolicy::Detach;
    static constexpr bool acyclic = true;

    world::Entity parent;
    SpaceTransform transform;

    world::Entity target() const { return parent; }
    void detach(const world::World &world, world::Entity self);
};

/// The transform when it is of kind `Kind`, such as the `RigidTransform` physics and robots require.
template <typename Kind> ConstOptionRef<Kind> transformAs(const SpaceTransform &transform) {
    if (const Kind *value = std::get_if<Kind>(&transform)) {
        return std::cref(*value);
    }
    return none;
}

/// Keeps every `WorldFromLocal` the composition of the `ParentFromLocal`s up the spatial parents. An entity is placed,
/// having a world transform, when it has a parent-from-local transform and its parent, if it has one, is placed.
class TransformHierarchy
    : public world::Derivation<TransformHierarchy, world::Reads<ParentFromLocal>, world::Writes<WorldFromLocal>> {
public:
    explicit TransformHierarchy(world::World &world);

    /// Recomputes the world transform of every entity whose parent-from-local transform changed since the last update,
    /// and of its descendants, parents first.
    void update(Context &context);

private:
    static void recompute(Context &context, world::Entity entity, const Option<SpaceTransform> &world_from_parent);
    static Option<SpaceTransform> worldFromParent(const Context &context, world::Entity entity);

    world::ChangeCursor<ParentFromLocal> locals_;
};

/// Maps `source`'s local space to `destination`'s; none unless both have a world transform.
Option<SpaceTransform> destinationFromSource(world::Access<world::Reads<const WorldFromLocal>> world,
                                             world::Entity destination, world::Entity source);

} // namespace vernon

#endif

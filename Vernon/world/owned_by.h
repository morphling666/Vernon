#ifndef VERNON_WORLD_OWNED_BY_H
#define VERNON_WORLD_OWNED_BY_H

#include "world/world.h"

#include <string_view>

namespace vernon::world {

/// The entity is a part of `owner` and is destroyed with it. Ownership is composition only; where an entity sits is
/// the scene's spatial parent, which need not be its owner.
struct OwnedBy {
    static constexpr std::string_view type_name = "vernon:OwnedBy";
    static constexpr RelationPolicy policy = RelationPolicy::Cascade;
    static constexpr bool acyclic = true;

    Entity owner;

    Entity target() const { return owner; }
};

} // namespace vernon::world

#endif

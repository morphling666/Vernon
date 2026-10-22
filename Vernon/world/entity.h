#ifndef VERNON_WORLD_ENTITY_H
#define VERNON_WORLD_ENTITY_H

#include "utils/types.h"

#include <functional>
#include <limits>
#include <string>

namespace vernon::world {

/// A generational reference to an entity of a `World`. Generation 0 is never alive, so a default entity names none.
struct Entity {
    u32 index{std::numeric_limits<u32>::max()};
    u32 generation{0};

    bool valid() const { return generation != 0; }
    friend bool operator==(Entity left, Entity right) {
        return left.index == right.index && left.generation == right.generation;
    }
    friend bool operator!=(Entity left, Entity right) { return !(left == right); }
};

/// The id an entity keeps across saves and loads; never 0.
using StableId = u64;

inline std::string describe(Entity entity) {
    return "entity " + std::to_string(entity.index) + "v" + std::to_string(entity.generation);
}

} // namespace vernon::world

template <> struct std::hash<vernon::world::Entity> {
    size_t operator()(vernon::world::Entity entity) const noexcept {
        return std::hash<vernon::u64>()((static_cast<vernon::u64>(entity.generation) << 32) | entity.index);
    }
};

#endif

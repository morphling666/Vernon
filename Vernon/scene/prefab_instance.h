#ifndef VERNON_SCENE_PREFAB_INSTANCE_H
#define VERNON_SCENE_PREFAB_INSTANCE_H

#include "world/entity.h"

#include <string>
#include <string_view>

namespace vernon {

/// Places a prefab: what spawning it made under the entity are its parts, which scene files do not save but spawn
/// again on loading, so editing the prefab changes every scene placing it. Exactly one of `asset` and `path` is set.
struct PrefabInstance {
    static constexpr std::string_view type_name = "vernon:PrefabInstance";

    /// A cooked prefab's asset id.
    std::string asset;
    /// A model or URDF file the prefab is imported from.
    std::string path;
    /// Whether an imported URDF's base is fixed rather than free.
    bool fixed_base{false};
};

/// Tags an entity that spawning `instance` made. Its path, the chain of names down the ownership from the instance,
/// names it across loads, and its id derives from the instance's id and the path.
struct PrefabPart {
    world::Entity instance;
    std::string path;
};

} // namespace vernon

#endif
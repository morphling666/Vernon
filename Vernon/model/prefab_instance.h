#ifndef VERNON_SCENE_PREFAB_INSTANCE_H
#define VERNON_SCENE_PREFAB_INSTANCE_H

#include "animation/skeleton.h"
#include "world/entity.h"

#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace vernon {

/// Places a prefab: what spawning it made under the entity are its parts, which scene files do not save but spawn
/// again on loading, so editing the prefab changes every scene placing it. Exactly one of `asset` and `path` is set.
struct PrefabInstance {
    static constexpr std::string_view type_name = "vernon:PrefabInstance";

    /// A cooked prefab's asset id.
    std::string asset;
    /// A native model file (`.gltf`, `.glb`, `.obj`) the prefab is imported from.
    std::string path;
    /// Deprecated: URDF/MJCF robots now cook offline into `.cooked.vprefab` assets; kept for scene schema
    /// compatibility.
    bool fixed_base{false};
};

/// The kinematic skeletons over the bones spawning a prefab instance made, in the prefab's order, which its clips bind
/// to. It is replaced whenever the parts are spawned again, and like them is not saved.
struct PrefabSkeletons {
    std::vector<std::shared_ptr<Skeleton>> skeletons;
};

/// Tags an entity that spawning `instance` made. Its path, the chain of names down the ownership from the instance,
/// names it across loads, and its id derives from the instance's id and the path.
struct PrefabPart {
    world::Entity instance;
    std::string path;
};

} // namespace vernon

#endif
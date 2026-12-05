#ifndef VERNON_API_ANIMATOR_H
#define VERNON_API_ANIMATOR_H

#include "animation/skin_animation_system.h"
#include "utils/result.hpp"
#include "world/world.h"

#include <memory>
#include <string>
#include <vector>

namespace vernon::api {

/// Plays the clips of a prefab instance's prefab on the skeletons spawning its parts made (`PrefabSkeletons`), on a
/// clock of its own that only `update` advances. Once the parts are spawned again, as loading a scene does, it poses
/// nothing and playing is an error. The world must outlive it.
class Animator {
public:
    /// The animator of `instance`, a spawned `PrefabInstance`, its clips bound to its skeletons by joint name.
    static Result<std::unique_ptr<Animator>, std::string> create(world::World &world, world::Entity instance);

    world::World &world() const { return *world_; }
    /// The seconds the first clip named `name` lasts.
    Result<f64, std::string> clipDuration(const std::string &name) const;
    /// Plays the first clip named `name` from its start, looping it or holding its last pose, and poses it.
    Result<Unit, std::string> play(const std::string &name, bool loop);
    /// Advances the playing clip by `seconds` and poses the skeletons.
    Result<Unit, std::string> update(f64 seconds);

private:
    Animator(world::World &world, world::Entity instance, std::vector<std::shared_ptr<Skeleton>> skeletons);
    /// Whether the skeletons it binds are still the instance's.
    Result<Unit, std::string> posing() const;

    world::World *world_;
    world::Entity instance_;
    std::vector<std::shared_ptr<Skeleton>> skeletons_;
    SkinAnimationSystem animation_;
    f64 time_{0.0};
};

} // namespace vernon::api

#endif

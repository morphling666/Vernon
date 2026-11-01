#include "api/animator.h"

#include "animation/animation.h"
#include "api/prefab_instance.h"
#include "asset/asset_service.h"
#include "model/model.h"
#include "utils/format.hpp"

#include <algorithm>
#include <utility>

namespace vernon::api {

Animator::Animator(world::World &world, world::Entity instance, std::vector<std::shared_ptr<Skeleton>> skeletons)
    : world_(&world), instance_(instance), skeletons_(std::move(skeletons)), animation_(world) {}

Result<std::unique_ptr<Animator>, std::string> Animator::create(world::World &world, world::Entity instance) {
    auto placed = world.get<PrefabInstance>(instance);
    auto spawned = world.get<PrefabSkeletons>(instance);
    if (!placed || !spawned) {
        return Err(utils::format("{} is no spawned prefab instance", world::describe(instance)));
    }
    auto prefab = prefabOf(placed->get());
    if (!prefab) {
        return Err(std::move(prefab).unwrap_err());
    }
    std::unique_ptr<Animator> animator(new Animator(world, instance, spawned->get().skeletons));
    std::vector<AnimationClip> clips;
    for (const asset::AssetId &id : prefab.unwrap()->animations) {
        auto animation = asset::AssetService::load<AnimationAsset>(id);
        if (!animation) {
            return Err(std::move(animation).unwrap_err());
        }
        clips.push_back(bindAnimation(*animation.unwrap(), animator->skeletons_));
    }
    animator->animation_.setSkeleton(animator->skeletons_);
    animator->animation_.setAnimationClips(std::move(clips));
    return Ok(std::move(animator));
}

Result<Unit, std::string> Animator::posing() const {
    if (!world_->alive(instance_) || !world_->get<PrefabSkeletons>(instance_) ||
        world_->get<PrefabSkeletons>(instance_)->get().skeletons != skeletons_) {
        return Err(utils::format("the parts of {} were destroyed or spawned again", world::describe(instance_)));
    }
    return Ok(unit);
}

Result<f64, std::string> Animator::clipDuration(const std::string &name) const {
    const std::vector<AnimationClip> &clips = animation_.clips();
    const auto found =
        std::find_if(clips.begin(), clips.end(), [&](const AnimationClip &clip) { return clip.name == name; });
    if (found == clips.end()) {
        return Err("no clip is named " + name);
    }
    return Ok(static_cast<f64>(duration(*found)));
}

Result<Unit, std::string> Animator::play(const std::string &name, bool loop) {
    if (auto alive = posing(); !alive) {
        return alive;
    }
    if (animation_.findClip(name) == nullptr) {
        return Err("no clip is named " + name);
    }
    animation_.setActiveClip(name);
    animation_.setLooping(loop);
    time_ = 0.0;
    animation_.evaluateSkin(*world_, 0.0F);
    return Ok(unit);
}

Result<Unit, std::string> Animator::update(f64 seconds) {
    if (auto alive = posing(); !alive) {
        return alive;
    }
    time_ += seconds;
    animation_.evaluateSkin(*world_, static_cast<float>(time_));
    return Ok(unit);
}

} // namespace vernon::api

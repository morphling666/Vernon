#include "py_animated_model.h"
#include "py_allowed.h"

#include "api/generated/vernon_api_cpp.h"
#include "asset/asset_service.h"
#include "scene/model.h"
#include "scene/model_asset_providers.h"

#include <stdexcept>

namespace vernon {
namespace {

world::World &worldOf(const api::python::World &world) {
    auto found = api::worldTable().find(world.handle().bits, "world");
    if (!found) {
        throw std::runtime_error(found.unwrap_err().message);
    }
    return found.unwrap().get();
}

asset::AssetHandle<PrefabAsset> importOrThrow(const std::string &path) {
    auto prefab = importModel(path);
    if (!prefab) {
        throw std::runtime_error("cannot import " + path + ": " + prefab.unwrap_err());
    }
    return std::move(prefab).unwrap();
}

} // namespace

PyAnimatedModel::PyAnimatedModel(const api::python::World &world, const std::string &path, VernonEngineEntity parent)
    : world_(&worldOf(world)), animation_(*world_) {
    requireAllowed(world::checkStructural(*world_));
    const world::Entity under = api::fromC(parent);
    if (!world_->alive(under)) {
        throw std::runtime_error("the parent of " + path + " is not alive");
    }
    auto spawned = spawn(*world_, *importOrThrow(path), under);
    if (!spawned) {
        throw std::runtime_error(spawned.unwrap_err());
    }
    animation_.setSkeleton(spawned.unwrap().kinematicSkeletons());
    animation_.setAnimationClips(std::move(spawned.unwrap().clips));
}

std::vector<std::string> PyAnimatedModel::addAnimations(const std::string &path) {
    const asset::AssetHandle<PrefabAsset> prefab = importOrThrow(path);
    std::vector<AnimationClip> clips;
    std::vector<std::string> names;
    for (const asset::AssetId &id : prefab->animations) {
        auto animation = asset::AssetService::load<AnimationAsset>(id);
        if (!animation) {
            throw std::runtime_error(animation.unwrap_err());
        }
        clips.push_back(bindAnimation(*animation.unwrap(), animation_.getSkeletons()));
        names.push_back(clips.back().name);
    }
    animation_.addAnimationClips(std::move(clips));
    return names;
}

std::vector<std::string> PyAnimatedModel::clipNames() const {
    std::vector<std::string> names;
    for (const AnimationClip &clip : animation_.clips()) {
        names.push_back(clip.name);
    }
    return names;
}

f64 PyAnimatedModel::clipDuration(const std::string &name) {
    const AnimationClip *found = animation_.findClip(name);
    if (found == nullptr) {
        throw std::invalid_argument("no clip is named " + name);
    }
    return duration(*found);
}

void PyAnimatedModel::play(const std::string &name, bool loop) {
    if (animation_.findClip(name) == nullptr) {
        throw std::invalid_argument("no clip is named " + name);
    }
    animation_.setActiveClip(name);
    animation_.setLooping(loop);
    requireAllowed(world::checkWrite(*world_, world::typeName<ParentFromLocal>()));
    time_ = 0.0;
    animation_.evaluateSkin(*world_, 0.0F);
}

Eigen::Vector3f PyAnimatedModel::removeRootMotion(const std::string &clip, const std::string &joint) {
    AnimationClip *found = animation_.findClip(clip);
    if (found == nullptr) {
        throw std::invalid_argument("no clip is named " + clip);
    }
    const std::vector<std::shared_ptr<Skeleton>> &skeletons = animation_.getSkeletons();
    for (usize skeleton = 0; skeleton < skeletons.size(); ++skeleton) {
        const int id = skeletons[skeleton]->getJointId(joint);
        if (id >= 0) {
            return vernon::removeRootMotion(*found, static_cast<i32>(skeleton), id);
        }
    }
    throw std::invalid_argument("no skeleton has a joint named " + joint);
}

void PyAnimatedModel::update(f64 seconds) {
    requireAllowed(world::checkWrite(*world_, world::typeName<ParentFromLocal>()));
    time_ += seconds;
    animation_.evaluateSkin(*world_, static_cast<float>(time_));
}

} // namespace vernon

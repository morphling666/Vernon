#ifndef VERNON_PYTHON_ANIMATED_MODEL_H
#define VERNON_PYTHON_ANIMATED_MODEL_H

#include "animation/skin_animation_system.h"
#include "api/generated/vernon_api_python.h"

#include <Eigen/Core>

#include <string>
#include <vector>

namespace vernon {

/// A model file spawned into a world under a parent entity, posed by the clips it plays on its skeletons. It keeps its
/// own clock, advanced by `update`, since Python systems run outside the engine's system graph. The world must outlive
/// it; its entities belong to the parent, which destroys them.
class PyAnimatedModel {
public:
    PyAnimatedModel(const api::python::World &world, const std::string &path, VernonEngineEntity parent);
    PyAnimatedModel(const PyAnimatedModel &) = delete;
    PyAnimatedModel &operator=(const PyAnimatedModel &) = delete;

    /// Binds the animations of the model file at `path` to this model's skeletons by joint name; returns their names.
    std::vector<std::string> addAnimations(const std::string &path);
    std::vector<std::string> clipNames() const;
    /// The seconds the first clip named `name` lasts.
    f64 clipDuration(const std::string &name);
    /// Plays the first clip named `name` from its start, looping it or holding its last pose.
    void play(const std::string &name, bool loop);
    /// Makes the first clip named `clip` loop in place on joint `joint`; returns the root motion removed, in meters per
    /// second in the joint's parent space.
    Eigen::Vector3f removeRootMotion(const std::string &clip, const std::string &joint);
    /// Advances the playing clip by `seconds` and poses the skeletons.
    void update(f64 seconds);

private:
    world::World *world_;
    SkinAnimationSystem animation_;
    f64 time_{0.0};
};

} // namespace vernon

#endif

#ifndef VERNON_SKIN_ANIMATION_SYSTEM_H
#define VERNON_SKIN_ANIMATION_SYSTEM_H

#include "animation/animation.h"
#include "arch/ecs/system.h"

namespace vernon {

class Scene;

/// Drives per-frame keyframe evaluation for all objects that own a
/// SkinComponent.  Instead of holding its own copy of skeleton/keyframe
/// data, it queries Scene objects and operates on their SkinComponents.
class SkinAnimationSystem : public SystemBase {
public:
    SkinAnimationSystem(Scene *scene);
    void setAnimationClips(std::vector<AnimationClip> clips);

    void update() override;

    void reset();

private:
    void evaluateSkin(float time_stamp);

    Scene *scene_{nullptr};
    std::vector<AnimationClip> clips_;
    TimePoint start_time_;
    bool started_{false};
};

} // namespace vernon

#endif

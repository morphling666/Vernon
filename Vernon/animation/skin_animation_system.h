#ifndef VERNON_SKIN_ANIMATION_SYSTEM_H
#define VERNON_SKIN_ANIMATION_SYSTEM_H

#include "animation/animation.h"
#include "animation/skeleton.h"
#include "arch/ecs/system.h"

namespace vernon {

class Scene;

/// Drives per-frame keyframe evaluation for all objects that own a
/// SkinComponent.  Uses a Skeleton asset to resolve joint indices to
/// live scene joint pointers.
class SkinAnimationSystem : public SystemBase {
public:
    SkinAnimationSystem(Scene *scene);

    void setSkeleton(std::vector<std::shared_ptr<Skeleton>> skeletons);
    Skeleton *getSkeleton(i32 id = 0) const;
    const std::vector<std::shared_ptr<Skeleton>> &getSkeletons() const;

    void setAnimationClips(std::vector<AnimationClip> clips);
    void addAnimationClips(std::vector<AnimationClip> clips);

    int clipCount() const;
    int activeClipIndex() const;
    const std::string &activeClipName() const;
    void setActiveClip(int index);
    void setActiveClip(const std::string &name);

    bool looping() const;
    void setLooping(bool loop);

    void update() override;

    void reset();

private:
    void evaluateSkin(float time_stamp);

    Scene *scene_{nullptr};
    std::vector<std::shared_ptr<Skeleton>> skeletons_;
    std::vector<AnimationClip> clips_;
    int active_clip_{0};
    bool looping_{true};
    TimePoint start_time_;
    bool started_{false};
};

} // namespace vernon

#endif

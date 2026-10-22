#ifndef VERNON_SKIN_ANIMATION_SYSTEM_H
#define VERNON_SKIN_ANIMATION_SYSTEM_H

#include "animation/animation.h"
#include "animation/skeleton.h"
#include "arch/ecs/system.h"

namespace vernon {

/// Plays the active clip on the skeletons' joints, writing their `ParentFromLocal`.
class SkinAnimationSystem : public SystemBase {
public:
    explicit SkinAnimationSystem(world::World &world);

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

    world::World &world_;
    std::vector<std::shared_ptr<Skeleton>> skeletons_;
    std::vector<AnimationClip> clips_;
    int active_clip_{0};
    bool looping_{true};
    Option<Duration> start_time_;
};

} // namespace vernon

#endif

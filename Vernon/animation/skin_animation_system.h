#ifndef VERNON_SKIN_ANIMATION_SYSTEM_H
#define VERNON_SKIN_ANIMATION_SYSTEM_H

#include "animation/animation.h"
#include "animation/skeleton.h"
#include "scene/transform_hierarchy.h"
#include "world/schedule.h"

namespace vernon {

/// Plays the active clip on the skeletons' joints, writing their `ParentFromLocal`.
class SkinAnimationSystem : public world::System<SkinAnimationSystem, world::Reads<>, world::Writes<ParentFromLocal>> {
public:
    explicit SkinAnimationSystem(world::World &);

    void setSkeleton(std::vector<std::shared_ptr<Skeleton>> skeletons);
    Skeleton *getSkeleton(i32 id = 0) const;
    const std::vector<std::shared_ptr<Skeleton>> &getSkeletons() const;

    void setAnimationClips(std::vector<AnimationClip> clips);
    void addAnimationClips(std::vector<AnimationClip> clips);

    const std::vector<AnimationClip> &clips() const { return clips_; }
    /// The first clip named `name`; null when there is none.
    AnimationClip *findClip(const std::string &name);
    int clipCount() const;
    int activeClipIndex() const;
    const std::string &activeClipName() const;
    void setActiveClip(int index);
    void setActiveClip(const std::string &name);

    bool looping() const;
    void setLooping(bool loop);

    Result<Unit, std::string> run(const Context &world, const world::Clock &clock);

    void reset();

    /// Poses the skeletons' joints `time_stamp` seconds into the active clip, wrapped by its duration when looping. A
    /// player outside a schedule keeps its own clock and calls this.
    void evaluateSkin(const Context &world, float time_stamp);

private:
    std::vector<std::shared_ptr<Skeleton>> skeletons_;
    std::vector<AnimationClip> clips_;
    int active_clip_{0};
    bool looping_{true};
    Option<Duration> start_time_;
};

} // namespace vernon

#endif

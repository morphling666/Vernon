#include "skin_animation_system.h"

#include <algorithm>
#include <unordered_map>

using namespace Eigen;

namespace vernon {

SkinAnimationSystem::SkinAnimationSystem(world::World &) {}

void SkinAnimationSystem::setSkeleton(std::vector<std::shared_ptr<Skeleton>> skeletons) {
    skeletons_ = std::move(skeletons);
}

Skeleton *SkinAnimationSystem::getSkeleton(i32 id) const {
    if (id < 0 || id >= static_cast<int>(skeletons_.size())) {
        return nullptr;
    }
    return skeletons_[id].get();
}

const std::vector<std::shared_ptr<Skeleton>> &SkinAnimationSystem::getSkeletons() const { return skeletons_; }

void SkinAnimationSystem::setAnimationClips(std::vector<AnimationClip> clips) {
    clips_ = std::move(clips);
    active_clip_ = 0;
}

void SkinAnimationSystem::addAnimationClips(std::vector<AnimationClip> clips) {
    clips_.insert(clips_.end(), std::make_move_iterator(clips.begin()), std::make_move_iterator(clips.end()));
}

AnimationClip *SkinAnimationSystem::findClip(const std::string &name) {
    const auto found =
        std::find_if(clips_.begin(), clips_.end(), [&](const AnimationClip &clip) { return clip.name == name; });
    return found != clips_.end() ? &*found : nullptr;
}

int SkinAnimationSystem::clipCount() const { return static_cast<int>(clips_.size()); }

int SkinAnimationSystem::activeClipIndex() const { return active_clip_; }

const std::string &SkinAnimationSystem::activeClipName() const {
    static const std::string empty;
    if (active_clip_ < 0 || active_clip_ >= static_cast<int>(clips_.size())) {
        return empty;
    }
    return clips_[active_clip_].name;
}

void SkinAnimationSystem::setActiveClip(int index) {
    if (index >= 0 && index < static_cast<int>(clips_.size())) {
        active_clip_ = index;
        reset();
    }
}

void SkinAnimationSystem::setActiveClip(const std::string &name) {
    for (int i = 0; i < static_cast<int>(clips_.size()); ++i) {
        if (clips_[i].name == name) {
            setActiveClip(i);
            return;
        }
    }
}

bool SkinAnimationSystem::looping() const { return looping_; }

void SkinAnimationSystem::setLooping(bool loop) { looping_ = loop; }

Result<Unit, std::string> SkinAnimationSystem::run(const Context &world, const world::Clock &clock) {
    // The clip starts on the first frame there is one to play, not when the system does.
    if (skeletons_.empty() || clips_.empty()) {
        return Ok(unit);
    }
    if (!start_time_) {
        start_time_ = clock.time;
    }
    evaluateSkin(world, std::chrono::duration<float>(clock.time - *start_time_).count());
    return Ok(unit);
}

namespace {

/// The channels a clip sets on a joint at one time.
struct AnimatedChannels {
    Option<Eigen::Vector3d> translation;
    Option<utils::Rotation<f64, 3>> rotation;
    Option<Eigen::Vector3d> scale;
};

} // namespace

void SkinAnimationSystem::evaluateSkin(const Context &world, float time_stamp) {
    if (skeletons_.empty() || active_clip_ < 0 || active_clip_ >= static_cast<int>(clips_.size())) {
        return;
    }
    const auto &clip = clips_[active_clip_];
    const auto &key_frames = clip.key_frames;

    if (looping_) {
        const float length = duration(clip);
        if (length > 0.0F) {
            time_stamp = std::fmod(time_stamp, length);
        }
    }

    std::unordered_map<world::Entity, AnimatedChannels> updated_joints;
    int frame_size = static_cast<int>(key_frames.size());
    for (int idx = 0; idx < frame_size; ++idx) {
        const auto &keyframe = key_frames[idx];
        if (keyframe.timeStamp.empty()) {
            continue;
        }
        const Eigen::VectorXf transform = sample(keyframe, time_stamp);
        // update joints for all skeletons
        for (const auto &[skeleton_id, joint_idx] : keyframe.joint_index) {
            AnimatedChannels &joint = updated_joints[skeletons_[skeleton_id]->getJoint(joint_idx)];
            switch (keyframe.channel) {
            case TransformChannel::Translation:
                joint.translation = transform.head<3>().cast<f64>();
                break;
            case TransformChannel::Rotation: {
                const Eigen::Quaterniond quat =
                    Eigen::Quaterniond(transform.w(), transform.x(), transform.y(), transform.z()).normalized();
                joint.rotation = utils::Rotation<f64, 3>::nearest(quat.toRotationMatrix())
                                     .expect("a normalized quaternion is a rotation");
                break;
            }
            case TransformChannel::Scale:
                joint.scale = transform.head<3>().cast<f64>();
                break;
            }
        }
    }

    for (auto &[joint, animated] : updated_joints) {
        ParentFromLocal local = world.get<ParentFromLocal>(joint)->get();
        const auto current =
            utils::nearestVectorScale(local.transform).expect("an animated joint's transform is invertible");
        local.transform = utils::VectorScaleTransform<f64, 3>::from(
                              animated.rotation.value_or(current.rotation()), animated.scale.value_or(current.scale()),
                              animated.translation.value_or(current.translation()))
                              .expect("a clip keeps its joints invertible");
        world.set(joint, std::move(local)).expect("an animated joint is alive");
    }
}

void SkinAnimationSystem::reset() { start_time_.reset(); }

} // namespace vernon

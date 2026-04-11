#include "skin_animation_system.h"
#include "scene/scene.h"
#include <algorithm>
#include <unordered_map>

using namespace Eigen;

namespace vernon {

SkinAnimationSystem::SkinAnimationSystem(Scene *scene) : scene_(scene) {}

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

void SkinAnimationSystem::update() {
    if (scene_ == nullptr || skeletons_.empty() || clips_.empty()) {
        return;
    }
    if (active_clip_ < 0 || active_clip_ >= static_cast<int>(clips_.size())) {
        return;
    }

    if (!started_) {
        start_time_ = std::chrono::high_resolution_clock::now();
        started_ = true;
    }

    auto now = std::chrono::high_resolution_clock::now();
    float elapsed = std::chrono::duration<float>(now - start_time_).count();

    evaluateSkin(elapsed);
}

enum ChannelMask : u8 { HasTranslation = 1, HasRotation = 2, HasScale = 4 };

struct TransformTRS {
    Eigen::Vector3f translation{Eigen::Vector3f::Zero()};
    Eigen::Matrix3f rotation{Eigen::Matrix3f::Identity()};
    Eigen::Vector3f scale{Eigen::Vector3f::Ones()};
    u8 mask{0};
};

void SkinAnimationSystem::evaluateSkin(float time_stamp) {
    const auto &clip = clips_[active_clip_];
    const auto &key_frames = clip.key_frames;

    // compute clip duration and apply looping
    if (looping_ && !key_frames.empty()) {
        float duration = 0.0F;
        for (const auto &key_frame : key_frames) {
            if (!key_frame.timeStamp.empty()) {
                duration = std::max(duration, key_frame.timeStamp.back());
            }
        }
        if (duration > 0.0F) {
            time_stamp = std::fmod(time_stamp, duration);
        }
    }

    std::unordered_map<utils::Transform3f *, TransformTRS> updated_joints;
    std::unordered_set<SkinComponent *> updated_skins;
    int frame_size = static_cast<int>(key_frames.size());
    for (int idx = 0; idx < frame_size; ++idx) {
        const auto &keyframe = key_frames[idx];
        int ts_size = static_cast<int>(keyframe.timeStamp.size());
        if (ts_size == 0) {
            continue;
        }

        auto upper = std::upper_bound(keyframe.timeStamp.begin(), keyframe.timeStamp.end(), time_stamp);
        int next_idx = static_cast<int>(upper - keyframe.timeStamp.begin());
        int prev_idx = std::max(0, next_idx - 1);
        next_idx = std::min(next_idx, ts_size - 1);

        float prev_ts = keyframe.timeStamp[prev_idx];
        VectorXf prev_trans = keyframe.transform[prev_idx];
        float next_ts = keyframe.timeStamp[next_idx];
        VectorXf next_trans = keyframe.transform[next_idx];

        Eigen::VectorXf transform = interpolationTransform(keyframe.interpolation, keyframe.channel, time_stamp,
                                                           prev_ts, next_ts, prev_trans, next_trans);
        // update joints for all skeletons
        for (const auto &[skeleton_id, joint_idx] : keyframe.joint_index) {
            auto *skeleton = skeletons_[skeleton_id].get();
            auto *joint = skeleton->getJoint(joint_idx);
            switch (keyframe.channel) {
            case TransformChannel::Translation:
                updated_joints[joint].translation = transform;
                updated_joints[joint].mask |= HasTranslation;
                break;
            case TransformChannel::Rotation: {
                Eigen::Quaternionf quat(transform.w(), transform.x(), transform.y(), transform.z());
                updated_joints[joint].rotation = quat.toRotationMatrix();
                updated_joints[joint].mask |= HasRotation;
                break;
            }
            case TransformChannel::Scale:
                updated_joints[joint].scale = transform;
                updated_joints[joint].mask |= HasScale;
                break;
            }
            const auto &skins = skeleton->skinsForJoint(joint_idx);
            updated_skins.insert(skins.begin(), skins.end());
        }
    }

    for (auto &[joint, trs] : updated_joints) {
        Eigen::Vector3f origin = (trs.mask & HasTranslation) != 0 ? trs.translation : joint->relativeOrigin();
        Eigen::Matrix3f axis = (trs.mask & HasRotation) != 0 ? trs.rotation : joint->relativeAxis();
        joint->setRelativeFrame(origin, axis);
        if ((trs.mask & HasScale) != 0) {
            joint->setLocalScale(trs.scale);
        }
    }
    for (auto *skin : updated_skins) {
        skin->publish(SkinJointsUpdate{});
    }
}

void SkinAnimationSystem::reset() { started_ = false; }

} // namespace vernon

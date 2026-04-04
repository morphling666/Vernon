#include "skin_animation_system.h"
#include "scene/scene.h"
#include <algorithm>
#include <unordered_map>

using namespace Eigen;

namespace vernon {

SkinAnimationSystem::SkinAnimationSystem(Scene *scene) : scene_(scene) {}

void SkinAnimationSystem::setAnimationClips(std::vector<AnimationClip> clips) { clips_ = std::move(clips); }

void SkinAnimationSystem::update() {
    if (scene_ == nullptr || clips_.empty()) {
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
    int active_idx = 0;
    const auto &key_frames = clips_[active_idx].key_frames;
    std::unordered_map<utils::Transform3f *, TransformTRS> updated_joints;
    std::unordered_set<SkinComponent *> updated_skins;
    int frame_size = static_cast<int>(key_frames.size());
    for (int idx = 0; idx < frame_size; ++idx) {
        const auto &keyframe = key_frames[idx];
        int ts_size = static_cast<int>(keyframe.timeStamp.size());
        if (ts_size == 0) {
            continue;
        }

        // upper_bound → first timestamp > time_stamp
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

        switch (keyframe.channel) {
        case TransformChannel::Translation:
            updated_joints[keyframe.node].translation = transform;
            updated_joints[keyframe.node].mask |= HasTranslation;
            break;
        case TransformChannel::Rotation: {
            Eigen::Quaternionf quat(transform.w(), transform.x(), transform.y(), transform.z());
            updated_joints[keyframe.node].rotation = quat.toRotationMatrix();
            updated_joints[keyframe.node].mask |= HasRotation;
            break;
        }
        case TransformChannel::Scale:
            updated_joints[keyframe.node].scale = transform;
            updated_joints[keyframe.node].mask |= HasScale;
            break;
        }
        updated_skins.insert(keyframe.skins.begin(), keyframe.skins.end());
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

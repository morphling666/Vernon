#ifndef VERNON_ANIMATION_H
#define VERNON_ANIMATION_H

#include "utils/types.h"

#include <Eigen/Core>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon {

enum class InterpolationType : u8 { Linear, Step, CubicSpline };
enum class TransformChannel : u8 { Translation, Scale, Rotation };

/// One channel's keys. A rotation is a quaternion (x, y, z, w), the other channels 3-vectors. `timeStamp` ascends and
/// holds one time per key, as do `transform` and, for `CubicSpline` only, the tangents (value per second, glTF's
/// in-tangent a_k and out-tangent b_k).
struct KeyFrame {
    InterpolationType interpolation{InterpolationType::Linear};
    TransformChannel channel;
    // {skeleton_id, joint_idx}
    std::unordered_map<i32, i32> joint_index;
    std::vector<float> timeStamp;
    std::vector<Eigen::VectorXf> transform;
    std::vector<Eigen::VectorXf> in_tangent;
    std::vector<Eigen::VectorXf> out_tangent;
};

struct AnimationClip {
    std::string name;
    std::vector<KeyFrame> key_frames;
};

/// The time of the clip's last key: where it ends, and wraps when looping. Zero for a clip with no keys.
float duration(const AnimationClip &clip);

/// The channel's value at `time` as glTF samples it, held at the first key before it and at the last key after it; a
/// rotation comes out as a unit quaternion. The key frame must have at least one key.
Eigen::VectorXf sample(const KeyFrame &key_frame, float time);

/// Removes from `clip` the drift between the first and last keys of the translation it keys on joint `joint` of
/// skeleton `skeleton`, spread evenly over their time, so the clip loops in place. Returns the drift per second it
/// removed, in the joint's parent space: the root motion a character moves by instead. Zero when the clip keys no such
/// translation over a positive time.
Eigen::Vector3f removeRootMotion(AnimationClip &clip, i32 skeleton, i32 joint);

} // namespace vernon

#endif

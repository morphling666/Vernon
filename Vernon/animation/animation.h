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

struct KeyFrame {
    InterpolationType interpolation{InterpolationType::Linear};
    TransformChannel channel;
    // {skeleton_id, joint_idx}
    std::unordered_map<i32, i32> joint_index;
    std::vector<float> timeStamp;
    std::vector<Eigen::VectorXf> transform;
};

struct AnimationClip {
    std::string name;
    std::vector<KeyFrame> key_frames;
};

Eigen::VectorXf interpolationTransform(InterpolationType i_type, TransformChannel t_channel, float cur_fs,
                                       float prev_fs, float next_fs, Eigen::VectorXf &prev_trans,
                                       Eigen::VectorXf &next_trans);

} // namespace vernon

#endif

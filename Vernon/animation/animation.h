#ifndef VERNON_ANIMATION_H
#define VERNON_ANIMATION_H

#include "geometry/surface_mesh/skin.h"

namespace vernon {

enum class InterpolationType : u8 { Linear, Step, CubicSpline };

struct KeyFrame {
    InterpolationType interpolation{InterpolationType::Linear};
    TransformChannel channel;
    utils::Transform3f *node{nullptr};
    std::unordered_set<SkinComponent *> skins;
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

#include "animation.h"

#include <Eigen/Geometry>

namespace vernon {

Eigen::VectorXf interpolationTransform(InterpolationType i_type, TransformChannel t_channel, float cur_fs,
                                       float prev_fs, float next_fs, Eigen::VectorXf &prev_trans,
                                       Eigen::VectorXf &next_trans) {
    Eigen::VectorXf transform = Eigen::VectorXf::Zero(3);
    switch (i_type) {
    case InterpolationType::Linear: {
        float interpolation_val = 0;
        if (abs(next_fs - prev_fs) > 1e-4) {
            interpolation_val = (cur_fs - prev_fs) / (next_fs - prev_fs);
        }
        if (t_channel == TransformChannel::Rotation) {
            Eigen::Quaternionf prev_qua(prev_trans.w(), prev_trans.x(), prev_trans.y(), prev_trans.z());
            Eigen::Quaternionf next_qua(next_trans.w(), next_trans.x(), next_trans.y(), next_trans.z());
            Eigen::Quaternionf res = prev_qua.slerp(interpolation_val, next_qua);
            // cout<<"interpolation="<<res<<endl;
            // res = next_qua.slerp(interpolationValue, prev_qua);
            // cout<<"another interpolation="<<res<<endl;
            transform = Eigen::VectorXf::Zero(4);
            transform.x() = res.x();
            transform.y() = res.y();
            transform.z() = res.z();
            transform.w() = res.w();
        } else {
            transform = prev_trans + interpolation_val * (next_trans - prev_trans);
        }
        break;
    }
    case InterpolationType::Step:
        /// TODO: add Step interpolation
        break;
    case InterpolationType::CubicSpline:
        /// TODO: add CubicSpline interpolation
        break;
    }
    return transform;
}
} // namespace vernon

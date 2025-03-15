#include "animation.h"
#include "utils/transform.hpp"
#include <algorithm>
#include <iostream>
using namespace Eigen;

namespace vernon {

SkinAnimation::SkinAnimation() : SystemBase() {}

void SkinAnimation::loadSkeleton(std::vector<std::unique_ptr<Skeleton>> &skeleton) { skeletons = std::move(skeleton); }

void SkinAnimation::loadSkinAnimation(std::vector<KeyFrame> &keyFrame,
                                      std::vector<std::unordered_map<int, Joint *>> &joint) {
    keyFrames = keyFrame;
    joints = joint;
}

Eigen::Matrix4f interpolationTransform(InterpolationType i_type, TransformType t_type, float cur_fs, float prev_fs,
                                       float next_fs, VectorXf &prev_trans, VectorXf &next_trans) {
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    switch (i_type) {
    case InterpolationType::Linear: {
        float interpolationValue = 0;
        if (abs(next_fs - prev_fs) > 1e-4)
            interpolationValue = (cur_fs - prev_fs) / (next_fs - prev_fs);
        if (t_type == TransformType::Rotation) {
            Quaternionf prev_qua(prev_trans.w(), prev_trans.x(), prev_trans.y(), prev_trans.z());
            Quaternionf next_qua(next_trans.w(), next_trans.x(), next_trans.y(), next_trans.z());
            Quaternionf res = prev_qua.slerp(interpolationValue, next_qua);
            // cout<<"interpolation="<<res<<endl;
            // res = next_qua.slerp(interpolationValue, prev_qua);
            // cout<<"another interpolation="<<res<<endl;
            Matrix3f trans = res.toRotationMatrix();
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j)
                    transform(i, j) = trans(i, j);
            }
            // printMatrix(transform);
        } else {
            Vector3f res = prev_trans + interpolationValue * (next_trans - prev_trans);
            if (t_type == TransformType::Scale) {
                transform = utils::scale<float, 3>(transform, Eigen::Vector3f(res.x(), res.y(), res.z()));
            } else {
                transform = utils::translate<float, 3>(transform, Eigen::Vector3f(res.x(), res.y(), res.z()));
            }
        }
        break;
    }
    case InterpolationType::Step:
        break;
    case InterpolationType::CubicSpline:
        break;
    }
    return transform;
}

void SkinAnimation::fixedUpdate() {}

void SkinAnimation::update() {
    /// TODO: get elapse time and update animation
    // float elapsed_time = _graph->elapsedTime();
    // update(elapsed_time);
}

void SkinAnimation::update(float time_stamp) {
    int frame_size = keyFrames.size();
    int skin_size = joints.size();
    for (int i = 0; i < frame_size; ++i) {
        auto up = std::upper_bound(keyFrames[i].timeStamp.begin(), keyFrames[i].timeStamp.end(), time_stamp);
        int pos = up - keyFrames[i].timeStamp.begin();
        int timeStamp_size = keyFrames[i].timeStamp.size();
        if (pos >= timeStamp_size)
            pos = timeStamp_size - 1;
        float prev_ts = keyFrames[i].timeStamp[pos];
        VectorXf prev_trans = keyFrames[i].transform[pos];
        // std::cout<<"type="<<keyFrames[i].type<<",node="<<keyFrames[i].node<<std::endl;
        // std::cout<<"prev ts="<<prev_ts<<", prev trans="<<prev_trans<<std::endl;
        float next_ts = prev_ts;
        VectorXf next_trans = prev_trans;
        if (pos + 1 < timeStamp_size) {
            next_ts = keyFrames[i].timeStamp[pos + 1];
            next_trans = keyFrames[i].transform[pos + 1];
            // std::cout<<"next ts="<<next_ts<<",next trans="<<next_trans<<std::endl;
        }
        Eigen::Matrix4f transform = interpolationTransform(keyFrames[i].interpolation, keyFrames[i].type, time_stamp,
                                                           prev_ts, next_ts, prev_trans, next_trans);

        for (int j = 0; j < skin_size; ++j) {
            joints[j][keyFrames[i].node]->setTransform(transform, keyFrames[i].type);
            // std::cout<<"joint="<<j<<", node="<<keyFrames[i].node<<std::endl;
            break;
        }
    }
    for (int i = 0; i < skin_size; ++i) {
        for (auto it = joints[i].begin(); it != joints[i].end(); ++it) {
            it->second->jointMatrix = it->second->calcJointMatrix() * it->second->invBindMatrix;
            // std::cout<<"invbind mat:"<<it->second->invBindMatrix<<std::endl;
            // std::cout<<"joint mat:"<<it->second->jointMatrix <<std::endl;
        }
    }
}

void SkinAnimation::reset() {}

SkinAnimation::~SkinAnimation() {
    for (auto it = skeletons.begin(); it != skeletons.end(); ++it)
        it->reset();
}

} // namespace vernon

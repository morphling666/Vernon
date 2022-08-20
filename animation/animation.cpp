#include "animation.h"
#include <algorithm>
#include <iostream>
using namespace std;
using namespace Eigen;

namespace Vernon {

Animation::Animation() { interval = 1000.0 / 30; }

void Animation::setFrame(float frame) { interval = 1000.0 / frame; }

void Animation::update(float time_stamp) {}

void Animation::reset() {}

Animation::~Animation() {}

SkinAnimation::SkinAnimation() { interval = 1000.0 / 30; }

void SkinAnimation::loadSkeleton(vector<unique_ptr<Skeleton>> &skeleton) {
    skeletons = std::move(skeleton);
}

void SkinAnimation::loadSkinAnimation(
    vector<KeyFrame> &keyFrame, vector<unordered_map<int, Joint *>> &joint) {
    keyFrames = keyFrame;
    joints = joint;
}

glm::mat4 interpolationTransform(InterpolationType i_type, TransformType t_type,
                                 float cur_fs, float prev_fs, float next_fs,
                                 VectorXf &prev_trans, VectorXf &next_trans) {
    glm::mat4 transform(1.0);
    switch (i_type) {
    case LINEAR: {
        float interpolationValue = 0;
        if (abs(next_fs - prev_fs) > 1e-4)
            interpolationValue = (cur_fs - prev_fs) / (next_fs - prev_fs);
        if (t_type == ROTATION) {
            Quaternionf prev_qua(prev_trans.w(), prev_trans.x(), prev_trans.y(),
                                 prev_trans.z());
            Quaternionf next_qua(next_trans.w(), next_trans.x(), next_trans.y(),
                                 next_trans.z());
            Quaternionf res = prev_qua.slerp(interpolationValue, next_qua);
            // cout<<"interpolation="<<res<<endl;
            // res = next_qua.slerp(interpolationValue, prev_qua);
            // cout<<"another interpolation="<<res<<endl;
            Matrix3f trans = res.toRotationMatrix();
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j)
                    transform[j][i] = trans(i, j);
            }
            // printMatrix(transform);
        } else {
            Vector3f res =
                prev_trans + interpolationValue * (next_trans - prev_trans);
            if (t_type == SCALE) {
                transform =
                    glm::scale(transform, glm::vec3(res.x(), res.y(), res.z()));
            } else {
                transform = glm::translate(
                    transform, glm::vec3(res.x(), res.y(), res.z()));
            }
            //            cout<<"interpolation="<<res<<endl;
            //            printMatrix(transform);
        }
        break;
    }
    case STEP:
        break;
    case CUBICSPLINE:
        break;
    }
    return transform;
}

void SkinAnimation::update(float time_stamp) {
    int frame_size = keyFrames.size();
    int skin_size = joints.size();
    for (int i = 0; i < frame_size; ++i) {
        auto up = std::upper_bound(keyFrames[i].timeStamp.begin(),
                                   keyFrames[i].timeStamp.end(), time_stamp);
        int pos = up - keyFrames[i].timeStamp.begin();
        int timeStamp_size = keyFrames[i].timeStamp.size();
        if (pos >= timeStamp_size)
            pos = timeStamp_size - 1;
        float prev_ts = keyFrames[i].timeStamp[pos];
        VectorXf prev_trans = keyFrames[i].transform[pos];
        //        cout<<"type="<<keyFrames[i].type<<",node="<<keyFrames[i].node<<endl;
        //        cout<<"prev ts="<<prev_ts<<", prev trans="<<prev_trans<<endl;
        float next_ts = prev_ts;
        VectorXf next_trans = prev_trans;
        if (pos + 1 < timeStamp_size) {
            next_ts = keyFrames[i].timeStamp[pos + 1];
            next_trans = keyFrames[i].transform[pos + 1];
            // cout<<"next ts="<<next_ts<<",next trans="<<next_trans<<endl;
        }
        glm::mat4 transform = interpolationTransform(
            keyFrames[i].interpolation, keyFrames[i].type, time_stamp, prev_ts,
            next_ts, prev_trans, next_trans);

        for (int j = 0; j < skin_size; ++j) {
            joints[j][keyFrames[i].node]->setTransform(transform,
                                                       keyFrames[i].type);
            // cout<<"joint="<<j<<", node="<<keyFrames[i].node<<endl;
            break;
        }
    }
    for (int i = 0; i < skin_size; ++i) {
        for (auto it = joints[i].begin(); it != joints[i].end(); ++it) {
            it->second->jointMatrix =
                it->second->calcJointMatrix() * it->second->invBindMatrix;
            //            cout<<"invbind mat"<<endl;
            //            printMatrix(it->second->invBindMatrix);
            // cout<<"joint mat"<<endl;
            // printMatrix(it->second->jointMatrix);
            // cout << endl;
        }
    }
}

void SkinAnimation::reset() {}

SkinAnimation::~SkinAnimation() {
    for (auto it = skeletons.begin(); it != skeletons.end(); ++it)
        it->reset();
}

}

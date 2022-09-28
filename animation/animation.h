#ifndef ANIMATION_H
#define ANIMATION_H

#include "geometry/mesh/skin.h"
#include "utils/utils.h"
#include <unordered_map>

namespace Vernon {

enum InterpolationType { LINEAR, STEP, CUBICSPLINE };

struct KeyFrame {
    InterpolationType interpolation = LINEAR;
    TransformType type;
    int node = 1;
    std::vector<float> timeStamp;
    std::vector<Eigen::VectorXf> transform;
};

#define MAX_JOINT_SIZE 250

class Animation {
public:
    Animation();
    void setFrame(float frame);
    virtual void update(float time_stamp);
    virtual void reset();
    virtual ~Animation();
    float interval;
};

class SkinAnimation : public Animation {
public:
    SkinAnimation();
    void loadSkeleton(std::vector<std::unique_ptr<Skeleton>> &skeleton);
    void
    loadSkinAnimation(std::vector<KeyFrame> &keyFrame,
                      std::vector<std::unordered_map<int, Joint *>> &joint);
    void update(float time_stamp);
    void reset();
    ~SkinAnimation();
    std::vector<std::unique_ptr<Skeleton>> skeletons;
    std::vector<KeyFrame> keyFrames;
    std::vector<std::unordered_map<int, Joint *>> joints;
};

}

#endif

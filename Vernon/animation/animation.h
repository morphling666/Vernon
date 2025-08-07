#ifndef VERNON_ANIMATION_H
#define VERNON_ANIMATION_H

#include "arch/ecs/system.h"
#include "geometry/surface_mesh/skin.h"
#include <memory>
#include <unordered_map>

namespace vernon {

enum class InterpolationType { Linear, Step, CubicSpline };

struct KeyFrame {
    InterpolationType interpolation{InterpolationType::Linear};
    TransformType type;
    int node{1};
    std::vector<float> timeStamp;
    std::vector<Eigen::VectorXf> transform;
};

#define MAX_JOINT_SIZE 250

class SkinAnimation : public SystemBase {
public:
    SkinAnimation();
    void loadSkeleton(std::vector<std::unique_ptr<Skeleton>> &skeleton);
    void loadSkinAnimation(std::vector<KeyFrame> &keyFrame, std::vector<std::unordered_map<int, Joint *>> &joint);
    void fixedUpdate() override;
    void update() override;
    void update(float time_stamp);
    void reset();
    ~SkinAnimation();
    std::vector<std::unique_ptr<Skeleton>> skeletons;
    std::vector<KeyFrame> keyFrames;
    std::vector<std::unordered_map<int, Joint *>> joints;
};

} // namespace vernon

#endif

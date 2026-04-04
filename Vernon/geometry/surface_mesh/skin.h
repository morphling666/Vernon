#ifndef VERNON_SKIN_H
#define VERNON_SKIN_H

#include "utils/event.h"
#include "utils/transform.hpp"
#include "utils/types.h"
#include <Eigen/Eigen>
#include <vector>

namespace vernon {

enum class TransformChannel : u8 { Translation, Scale, Rotation };

struct SkinJointsUpdate {};

class SkinComponent : public utils::EventBundle {
public:
    SkinComponent(std::vector<utils::Transform3f *> joints, std::vector<Eigen::Matrix4f> inv_bind,
                  utils::Transform3f *skeleton = nullptr);

    u32 jointCount() const;

    const std::vector<utils::Transform3f *> &joints() const;

    const std::vector<Eigen::Matrix4f> &invBindMatrix() const;

private:
    // global node id
    utils::Transform3f *skeleton_{nullptr};
    std::vector<utils::Transform3f *> joints_;
    std::vector<Eigen::Matrix4f> inv_bind_mat_;
};

} // namespace vernon

#endif // SKIN_H

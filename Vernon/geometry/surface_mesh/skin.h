#ifndef VERNON_SKIN_H
#define VERNON_SKIN_H

#include "utils/event.h"
#include "utils/graph.h"
#include "utils/transform.hpp"
#include "utils/types.h"
#include <Eigen/Eigen>
#include <string>

namespace vernon {

enum class TransformChannel : u8 { Translation, Scale, Rotation };

struct SkinJointsUpdate {};

class SkinComponent : public utils::EventBundle {
public:
    SkinComponent(std::vector<utils::Transform3f *> joints, utils::Transform3f *skeleton = nullptr,
                  std::string name = "");
    SkinComponent(std::vector<utils::Transform3f *> joints, std::vector<Eigen::Matrix4f> inv_bind,
                  utils::Transform3f *skeleton = nullptr, std::string name = "");

    const std::string &name() const;

    u32 jointCount() const;

    const std::vector<utils::Transform3f *> &joints() const;

    const std::vector<Eigen::Matrix4f> &invBindMatrix() const;

private:
    std::string name_;
    // global node id
    utils::Transform3f *skeleton_{nullptr};
    std::vector<utils::Transform3f *> joints_;
    std::vector<Eigen::Matrix4f> inv_bind_mat_;
};

} // namespace vernon

#endif // SKIN_H

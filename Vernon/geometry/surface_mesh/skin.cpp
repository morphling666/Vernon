#include "skin.h"

namespace vernon {

SkinComponent::SkinComponent(std::vector<utils::Transform3f *> joints, std::vector<Eigen::Matrix4f> inv_bind,
                             utils::Transform3f *skeleton)
    : joints_(std::move(joints)), inv_bind_mat_(std::move(inv_bind)), skeleton_(skeleton) {}

u32 SkinComponent::jointCount() const { return joints_.size(); }

const std::vector<utils::Transform3f *> &SkinComponent::joints() const { return joints_; }

const std::vector<Eigen::Matrix4f> &SkinComponent::invBindMatrix() const { return inv_bind_mat_; }

} // namespace vernon

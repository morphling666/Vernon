#ifndef VERNON_BONE_BUFFER_H
#define VERNON_BONE_BUFFER_H

#include "render/renderer.h"
#include "render/shader/shader.h"
#include "render/texture/texture.h"
#include "utils/types.h"
#include <Eigen/Core>
#include <vector>

namespace vernon::render {

/// \brief GPU texture buffer object (TBO) storing per-skin joint matrices.
/// skin_mesh.vert samples this via: uniform samplerBuffer boneTexture;
/// Each joint occupies 4 texels (one mat4 = 4 x vec4).
class BoneBuffer {
public:
    BoneBuffer(u32 joint_count);

    void upload(const std::vector<Eigen::Matrix4f> &joint_matrices);
    void bind(Shader &shader) const;

    u32 jointCount() const { return joint_count_; }
    bool valid() const { return texture_.valid() && buffer_.valid(); }
    u32 bufferId() const { return buffer_.getBufferId(); }
    u32 textureId() const { return texture_.textureId(); }

    ~BoneBuffer() = default;

private:
    u32 joint_count_{0};
    TextureBufferObject buffer_;
    TextureBuffer texture_;
};

} // namespace vernon::render

#endif

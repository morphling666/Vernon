#include "bone_buffer.h"

#include "backends/OpenGL/opengl_impl.h"

namespace vernon::render {

BoneBuffer::BoneBuffer(u32 joint_count) : joint_count_(joint_count) {
    auto byte_size = static_cast<usize>(joint_count) * sizeof(Eigen::Matrix4f);
    buffer_.createBuffer(byte_size);
    texture_.create(buffer_.getBufferId(), GL_RGBA32F);
}

void BoneBuffer::upload(const std::vector<Eigen::Matrix4f> &joint_matrices) {
    if (!buffer_.valid() || joint_matrices.empty()) {
        return;
    }
    auto byte_size = joint_matrices.size() * sizeof(Eigen::Matrix4f);
    buffer_.updateData(joint_matrices.data(), byte_size);
}

void BoneBuffer::bind(Shader &shader) const {
    if (!texture_.valid()) {
        return;
    }

    int sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&sampler, UniformType::SamplerBuffer, 1, "boneTexture");
    texture_.bindTexture(GL_TEXTURE0 + sampler);

    int bones = static_cast<int>(joint_count_);
    shader.SetUniformLocation(&bones, UniformType::Int, 1, "bonesPerInstance");
}

} // namespace vernon::render

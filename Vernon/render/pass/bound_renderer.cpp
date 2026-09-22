#include "bound_renderer.h"
#include "asset/asset_service.h"
#include "backends/OpenGL/opengl_impl.h"
#include "render/pass/render_group.h"
#include "scene/scene.h"

using namespace vernon::geometry;

namespace vernon::render {

void DrawList::addPrimitive(std::vector<Eigen::Vector3f> pos) {
    VertexAttrTag tag{VertexAttrTag::Position};
    int cur_size = attr_buffer_[tag].size();
    for (int i = 0; i < pos.size(); ++i) {
        attr_buffer_[tag].append<f32>(pos[i]);
        index_buffer_.emplace_back(cur_size + i);
    }
}

void LineDrawList::addAABB(const geometry::AxisAlignedBound3f &aabb) {
    const auto &min_v = aabb.minVertex();
    const auto &max_v = aabb.maxVertex();

    Eigen::Vector3f left_front_bottom(min_v.x(), min_v.y(), max_v.z());
    Eigen::Vector3f right_front_bottom(max_v.x(), min_v.y(), max_v.z());
    Eigen::Vector3f right_back_bottom(max_v.x(), min_v.y(), min_v.z());

    Eigen::Vector3f left_back_top(min_v.x(), max_v.y(), min_v.z());
    Eigen::Vector3f left_front_top(min_v.x(), max_v.y(), max_v.z());
    Eigen::Vector3f right_back_top(max_v.x(), max_v.y(), min_v.z());
    // bottom lines
    addLine(min_v, left_front_bottom);
    addLine(left_front_bottom, right_front_bottom);
    addLine(right_front_bottom, right_back_bottom);
    addLine(right_back_bottom, min_v);
    // top lines
    addLine(left_back_top, left_front_top);
    addLine(left_front_top, max_v);
    addLine(max_v, right_back_top);
    addLine(right_back_top, left_back_top);
    // vertical lines
    addLine(min_v, left_back_top);
    addLine(left_front_bottom, left_front_top);
    addLine(right_front_bottom, max_v);
    addLine(right_back_bottom, right_back_top);
}

BVHRenderPass::BVHRenderPass(RenderContext *context, const utils::BVHTree *tree)
    : RenderPass("BVH Pass"), ctx_(context), tree_(tree) {
    shader_ = *asset::AssetService::load<Shader>("DefaultEdge").unwrap();
}

void BVHRenderPass::updateBVH() {
    lines_.clear();
    tree_->traverse([this](const utils::BVHNode &node) {
        if (node.node_type == utils::BVHNodeType::LeafNode) {
            lines_.addAABB(node.box);
        }
        // lines_.addAABB(node.box);
    });
    emitter_.clear();
    PrimitiveDrawBuffer draw_buffer;
    draw_buffer.createBuffers(lines_);
    for (const auto &[tag, buf] : draw_buffer.getStreamBuffers()) {
        emitter_.addStreamBuffer(buf);
    }
    emitter_.setIndexBuffer(draw_buffer.getIndexBuffer());
    // instance transform buffer
    VertexAttrTag tag = VertexAttrTag(VertexAttrTag::Transform);
    AttributeStream stream;
    stream.base_ptr = transform_.data();
    stream.dynamic = false;
    // setup layout
    stream.layout.stride = sizeof(Eigen::Matrix4f);
    stream.layout.count = 1;
    stream.layout.attr_offset[tag] = 0;
    stream.divisor = 1;
    // create stream buffer
    StreamBufferObject instance_vbo;
    instance_vbo.createStreamBuffer(stream);
    emitter_.addStreamBuffer(instance_vbo);
}

void BVHRenderPass::render() {
    updateBVH();
    std::shared_ptr<Camera> camera = ctx_->scene->getActiveCamera();

    Eigen::Vector3f color(0.0f, 0.8f, 1.0f);
    glDepthMask(GL_FALSE);
    // draw
    shader_.shaderBind();
    std::unordered_map<VertexAttrTag, int> locations;
    shader_.SetUniformLocation(camera->view().data(), UniformType::Matrix4, 1, "view");
    shader_.SetUniformLocation(camera->projection().data(), UniformType::Matrix4, 1, "projection");

    shader_.SetUniformLocation(color.data(), UniformType::Vector3, 1, "color");

    std::vector<ShaderInput> inputs(2);
    inputs[0] = ShaderInput{VertexAttrTag(VertexAttrTag::Position), 0, 1};
    inputs[1] = ShaderInput{VertexAttrTag(VertexAttrTag::Transform), 0, 4};
    emitter_.bindVertexAttrs(shader_.getProgramID(), inputs);
    emitter_.drawCall(DrawMode::Lines);
    shader_.shaderRelease();

    glDepthMask(GL_TRUE);
}

} // namespace vernon::render
#ifndef BOUND_RENDERER_H
#define BOUND_RENDERER_H

#include "render/render_pass.h"
#include "render/shader/shader.h"
#include "render_group.h"

namespace vernon::render {
class DrawList : public geometry::PrimitiveAttrBuffer {

protected:
    void addPrimitive(std::vector<Eigen::Vector3f> pos);
};

class VertexDrawList : public DrawList {
public:
    void addVertex(const Eigen::Vector3f &v) { addPrimitive({v}); }
};

class LineDrawList : public DrawList {
public:
    void addLine(const Eigen::Vector3f &v1, const Eigen::Vector3f &v2) { addPrimitive({v1, v2}); }
    void addAABB(const geometry::AxisAlignedBound3f &aabb);
};

class TriangleDrawList : public DrawList {
public:
    void addTriangle(const Eigen::Vector3f &v1, const Eigen::Vector3f &v2, const Eigen::Vector3f &v3) {
        addPrimitive({v1, v2, v3});
    }
};

/// \brief visualize bvh aabb
class BVHRenderPass : public RenderPass {
public:
    BVHRenderPass(RenderContext *context, const utils::BVHTree *tree = nullptr);
    void updateBVH();
    void render() override;

private:
    Shader shader_;
    LineDrawList lines_;
    Eigen::Matrix4f transform_{Eigen::Matrix4f::Identity()};
    RenderCommandEmitter emitter_;
    RenderContext *ctx_{nullptr};
    const utils::BVHTree *tree_{nullptr};
};

} // namespace vernon::render

#endif
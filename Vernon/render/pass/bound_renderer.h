#ifndef BOUND_RENDERER_H
#define BOUND_RENDERER_H

#include "geometry/common/bound.hpp"
#include "geometry/geometry.hpp"
#include "geometry/surface_mesh/mesh_manager.h"
#include "render/shader.h"
#include "render_group.h"
#include "utils/bvh.hpp"
// #include "utils/bvh.hpp"

namespace vernon {
class Object;
namespace render {

class BoundRenderPass : public RenderPass {
public:
    // connect scene event
    BoundRenderPass(Scene *scene = nullptr);
    void addObject(Object *obj);
    void removeObject(Object *obj);
    void addBound(geometry::AxisAlignedBound3f *aabb, const MaterialCOW &material);
    void addBound(geometry::SphereBound3f *sphere, const MaterialCOW &material);
    void removeBound(geometry::AxisAlignedBound3f *aabb);
    void removeBound(geometry::SphereBound3f *sphere);

protected:
    std::unordered_map<void *, std::unique_ptr<geometry::SurfaceMesh>> proxy_mesh;
    // MeshManager manager;
};

class DrawList {
public:
    const std::unordered_map<VertexAttrTag, VertexAttrBuffer> &attributeBuffer() const { return attr_buffer_; }
    const std::vector<int> &indexBuffer() const { return index_buffer_; }

protected:
    void addPrimitive(std::vector<Eigen::Vector3f> pos) {
        VertexAttrTag tag{VertexAttrTag::Position};
        int cur_size = attr_buffer_[tag].size();
        for (int i = 0; i < pos.size(); ++i) {
            attr_buffer_[tag].append(pos[i]);
            index_buffer_.emplace_back(cur_size + i);
        }
    }

private:
    std::unordered_map<VertexAttrTag, VertexAttrBuffer> attr_buffer_;
    std::vector<int> index_buffer_;
};

class VertexDrawList : public DrawList {
public:
    void addVertex(const Eigen::Vector3f &v) { addPrimitive({v}); }
};

class LineDrawList : public DrawList {
public:
    void addLine(const Eigen::Vector3f &v1, const Eigen::Vector3f &v2) { addPrimitive({v1, v2}); }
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
    BVHRenderPass(Scene *scene, utils::BVHTree *tree = nullptr);
    void updateBVH();
    void render() override;

private:
    void addAABBToDrawList(const geometry::AxisAlignedBound3f &aabb);

    Shader shader_;
    LineDrawList lines_;
    RenderCommandEmitter emitter_;
    Scene *scene_{nullptr};
    utils::BVHTree *tree_{nullptr};
};

} // namespace render
} // namespace vernon

#endif
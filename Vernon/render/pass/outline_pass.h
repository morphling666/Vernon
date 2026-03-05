#ifndef VERNON_OUTLINE_PASS_H
#define VERNON_OUTLINE_PASS_H

#include "render/render_pass.h"
#include "render_group.h"
#include <unordered_map>

namespace vernon::render {

/// \brief Outline pass:
// Cull front faces
// Slightly expand vertices along normal
// Draw in solid color
class OutlinePass : public render::RenderPass {
public:
    OutlinePass(RenderContext *content, SurfaceMeshInstanceRenderer *renderer,
                Eigen::Vector3f color = Eigen::Vector3f(0.3, 0.8, 1.0));
    void setColor(Eigen::Vector3f color);
    void addObject(Object *obj);
    void render() override;
    void clear();

private:
    void renderFace(MaterialRenderGroup &group);
    void renderMaterialFace(Shader &shader, RenderCommandEmitter &emitter, const std::vector<StreamBufferObject> &bos,
                            usize instance_count);

    RenderContext *ctx_;
    Eigen::Vector3f color_;
    std::unordered_map<const Primitive3f *, const geometry::SurfaceMesh *> comps_;
    SurfaceMeshInstanceRenderer *renderer_;
    Shader shader_;
};

} // namespace vernon::render
#endif
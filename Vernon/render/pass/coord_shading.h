#ifndef VERNON_COORD_SHADING_H
#define VERNON_COORD_SHADING_H

#include "render/render_pass.h"
#include "render/shader.h"
#include "render_group.h"
#include "scene/coordinator.h"

namespace vernon::render {

class CoordinatorRenderPass : public RenderPass {
public:
    CoordinatorRenderPass(RenderContext *context, Coordinator *coord);
    void render() override;

private:
    void renderFace(MaterialRenderGroup &group);
    void renderMaterialFace(Shader &shader, RenderCommandEmitter &emitter, const std::vector<u32> &ids,
                            usize instance_count);
    RenderContext *ctx_;
    Coordinator *coord_;
    SurfaceMeshPass mesh_pass_;
};

} // namespace vernon::render

#endif
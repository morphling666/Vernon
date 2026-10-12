#ifndef VERNON_COORD_SHADING_H
#define VERNON_COORD_SHADING_H

#include "mesh_preprocessor.h"
#include "render/render_pass.h"
#include "render/shader/shader.h"
#include "render_group.h"
#include "scene/coordinator.h"

namespace vernon::render {

class CoordinatorRenderPass : public RenderPass {
public:
    CoordinatorRenderPass(RenderContext *context, Coordinator *coord);
    void render() override;

private:
    void renderBatch(const DrawBatch &batch);
    void updateCoordinatorScale();

    RenderContext *ctx_;
    Coordinator *coord_;
    SurfaceMeshRenderer renderer_;
    MeshPreProcessor preprocessor_;
    CoordinateMode mode_{CoordinateMode::NoneMode};
};

} // namespace vernon::render

#endif

#ifndef MESH_PASS_H
#define MESH_PASS_H

#include "render/framebuffer.h"
#include "render/render_graph.h"

namespace Vernon {
namespace Render {

/// \brief screen-space ambient occlution
class SurfaceMeshPass : public RenderPass {
public:
    SurfaceMeshPass();
    void update();
    void render(Scene *scene) override;

protected:
};

} // namespace Render
} // namespace Vernon

#endif
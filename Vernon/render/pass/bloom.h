#ifndef BLOOM_H
#define BLOOM_H

#include "render/framebuffer.h"
#include "render/render_graph.h"

namespace Vernon {
namespace Render {

/// \brief bloom pass
class BloomPass : public RenderPass {
public:
    BloomPass(int width, int height);
    void update();

protected:
    void renderQuad();
    Shader bloom_shader;
};

} // namespace Render
} // namespace Vernon

#endif
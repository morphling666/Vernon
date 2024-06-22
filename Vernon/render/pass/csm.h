#ifndef CSM_RENDER_PASS
#define CSM_RENDER_PASS

#include "render/framebuffer.h"
#include "render/render_graph.h"

namespace Vernon {
namespace Render {

class CascadedShadowMapPass : public RenderPass {
public:
    CascadedShadowMapPass(const std::string_view &name, int width, int height, int slice = 1);
    void render(Scene *scene) override;
    void update() override;
    const Texture2D &getShadowTexture(int slice_id) const;

protected:
    int resolution_width;
    int resolution_height;
    int cascaded_slice;
    FrameBuffer _framebuffer;
    // GLuint shadowmap_framebuffer;
    Shader shader;
    // std::vector<GLuint> shadow_texture;
};

} // namespace Render
} // namespace Vernon

#endif
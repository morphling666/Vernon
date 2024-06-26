#ifndef BLOOM_H
#define BLOOM_H

#include "render/framebuffer.h"
#include "render/render_graph.h"

namespace Vernon {
namespace Render {

// bloom stuff
struct BloomMip {
    Eigen::Vector2f size;
    Eigen::Vector2i int_size;
    Texture2D texture;
};

/// \brief bloom pass
class BloomPass : public RenderPass {
public:
    BloomPass(int width, int height, int mip_level);
    void resize(int width, int height);
    void update();
    void renderDownsamples(const Texture2D &src_texture);
    void renderUpsamples(float filter_radius);
    void renderBloomTexture(const Texture2D &src_texture, float filter_radius);
    void render(Scene *scene);
    const Texture2D &bloomTexture() const { return mip_chain.at(0).texture; }
    const Texture2D &bloomMipTexture(int index) const;

protected:
    void renderQuad();
    int _width;
    int _height;
    bool karis_average_on_downsample;
    float exposure;
    float bloom_filter_radius;
    FrameBuffer _framebuffer;
    std::vector<BloomMip> mip_chain;
    Shader bloom_shader;
    Shader downsample_shader;
    Shader upsample_shader;
};

} // namespace Render
} // namespace Vernon

#endif
#ifndef BLOOM_H
#define BLOOM_H

#include "render/render_pass.h"
#include "render/render_target_scope.h"
#include "render/shader/shader.h"

namespace vernon {
namespace render {

// bloom stuff
struct BloomMip {
    Eigen::Vector2f size;
    Eigen::Vector2i int_size;
    Texture2D texture;
};

/// \brief bloom pass
class BloomPass : public RenderPass {
public:
    BloomPass(RenderContext *ctx, int width, int height, int mip_level);
    void resize(int width, int height);

    void renderDownsamples(const Texture2D &src_texture);
    void renderUpsamples(float filter_radius);
    void renderBloomTexture(const Texture2D &src_texture, float filter_radius);
    void render() override;
    const Texture2D &bloomTexture() const { return mip_chain.at(0).texture; }
    const Texture2D &bloomMipTexture(int index) const;

protected:
    int _width;
    int _height;
    RenderContext *context;
    bool karis_average_on_downsample;
    float exposure;
    float bloom_filter_radius;
    std::vector<BloomMip> mip_chain;
    Shader bloom_shader;
    Shader downsample_shader;
    Shader upsample_shader;
};

} // namespace render
} // namespace vernon

#endif

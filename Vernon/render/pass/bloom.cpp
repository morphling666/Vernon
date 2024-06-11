#include "bloom.h"
#include "env.h"

namespace Vernon {
namespace Render {

BloomPass::BloomPass(int width, int height) : RenderPass("bloom pass") {
    bloom_shader.shaderInit(vernon_base_dir + "shader/bloom/ssao.vert", vernon_base_dir + "shader/bloom/ssao.frag");
}

void BloomPass::renderQuad() {}

void BloomPass::update() {}

} // namespace Render
} // namespace Vernon
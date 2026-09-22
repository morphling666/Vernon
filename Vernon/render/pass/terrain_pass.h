#ifndef VERNON_RENDER_TERRAIN_RENDERER_H
#define VERNON_RENDER_TERRAIN_RENDERER_H

#include "render/render_pass.h"
#include "render/renderer.h"
#include "render/shader.h"
#include "scene/planet_actor.h"

namespace vernon::render {

class PlanetRenderer : public Renderer {
public:
    PlanetRenderer(PlanetActor *actor);
    PlanetActor *actor() { return actor_; }
    const StreamBufferObject &getStreamBuffer(u32 mip_level) const;
    const IndexBufferObject &getIndexBuffer(u32 mip_level) const;

private:
    std::vector<std::vector<f32>> mip_uvs_;
    std::vector<std::vector<i32>> mip_index_;
    std::vector<StreamBufferObject> stream_buffers_;
    std::vector<IndexBufferObject> index_buffers_;
    PlanetActor *actor_;
};

class PlanetRenderPass : public RenderPass {
public:
    PlanetRenderPass(RenderContext *context, PlanetRenderer *renderer);

    void update(const GlobalPosition &anchor);
    void render();

private:
    RenderContext *ctx_;
    Shader shader_;
    std::array<Texture2D, 5> layer_map_;
    Eigen::Matrix3f enu_basis_;
    PlanetRenderer *renderer_;
    // {lod, emitter}
    std::unordered_map<u32, RenderCommandEmitter> emitters_;
};

} // namespace vernon::render

#endif
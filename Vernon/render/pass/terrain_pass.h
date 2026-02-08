#ifndef VERNON_RENDER_TERRAIN_RENDERER_H
#define VERNON_RENDER_TERRAIN_RENDERER_H

#include "procedual_generator/landscape.h"
#include "render/render_pass.h"
#include "render/renderer.h"
#include "render/shader.h"
#include "render/texture.h"
#include <string>
#include <unordered_map>

namespace vernon::render {

class PlanetRenderer : public Renderer {
public:
    PlanetRenderer(Planet *planet) : planet_(planet) {}
    Planet *planet() { return planet_; }
    void submit(RenderCommandQueue &queue) {
        // for (auto &[fid, lod, i, j] : planet_->visible()) {
        //     auto &height_map = planet_->getHeightMap(fid, lod, i, j);
        //     RenderCommand cmd;
        //     cmd.material = height_map.material;
        //     cmd.vbos[UV2].createStream(stream);
        //     cmd.ebo.createIndexBuffer(index_buffer);
        //     queue.enqueue(cmd);
        // }
    }

private:
    std::unordered_map<TerrainChunkId, RenderCommand> cmds_;
    Planet *planet_;
};

class PlanetRenderPass : public RenderPass {
public:
    PlanetRenderPass(RenderContext *context, Planet *planet);

    void update(const GlobalPosition &anchor);
    void render();

private:
    struct ChunkInfo {
        Texture2D height_map;
        std::array<Texture2D, 4> layer_weight_map;
        bool active{true};
    };
    RenderContext *ctx_;
    Shader shader_;
    std::array<Texture2D, 4> layer_map_;
    Planet *planet_;
    std::vector<std::vector<f32>> mip_uvs_;
    std::vector<std::vector<i32>> mip_index_;
    std::vector<StreamBufferObject> stream_buffers_;
    std::vector<IndexBufferObject> index_buffers_;
    std::unordered_map<i32, std::unordered_map<TerrainChunkId, ChunkInfo>> chunks_;
};

} // namespace vernon::render

#endif
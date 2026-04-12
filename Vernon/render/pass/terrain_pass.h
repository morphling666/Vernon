#ifndef VERNON_RENDER_TERRAIN_RENDERER_H
#define VERNON_RENDER_TERRAIN_RENDERER_H

#include "procedual_generator/landscape.h"
#include "render/render_pass.h"
#include "render/renderer.h"

namespace vernon::render {

class PlanetRenderer : public Renderer {
public:
    PlanetRenderer(Planet *planet);
    Planet *planet() { return planet_; }
    const StreamBufferObject &getStreamBuffer(u32 mip_level) const;
    const IndexBufferObject &getIndexBuffer(u32 mip_level) const;

private:
    std::vector<std::vector<f32>> mip_uvs_;
    std::vector<std::vector<i32>> mip_index_;
    std::vector<StreamBufferObject> stream_buffers_;
    std::vector<IndexBufferObject> index_buffers_;
    Planet *planet_;
};

class PlanetRenderPass : public RenderPass {
public:
    PlanetRenderPass(RenderContext *context, PlanetRenderer *renderer);

    void update(const GlobalPosition &anchor);
    void render();

private:
    struct ChunkInfo {
        i32 lod;
        i32 u_idx;
        i32 v_idx;
        f32 height_min;
        f32 height_max;
        f32 skirt_depth;
        Eigen::Vector3f chunk_center_dir;
        Eigen::Vector3f chunk_origin;
        Texture2D height_map;
        std::array<Texture2D, 4> layer_weight_map;
    };
    RenderContext *ctx_;
    Shader shader_;
    std::array<Texture2D, 4> layer_map_;
    Eigen::Matrix3f enu_basis_;
    PlanetRenderer *renderer_;
    TerrainCameraParam camera_param_;
    // {lod, emitter}
    std::unordered_map<u32, RenderCommandEmitter> emitters_;
    // {lod, {fid, {chunk_id, chunk}}}
    std::unordered_map<u32, std::unordered_map<u32, std::unordered_map<TerrainChunkId, ChunkInfo>>> chunks_;
};

} // namespace vernon::render

#endif
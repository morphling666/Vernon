#ifndef VERNON_RENDER_TERRAIN_RENDERER_H
#define VERNON_RENDER_TERRAIN_RENDERER_H

#include "procedual_generator/landscape.h"
#include "render/camera.h"
#include "render/renderer.h"
#include "render/shader.h"
#include "render/texture.h"
#include <string>
#include <unordered_map>
#include <vector>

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

class PlanetRenderPass {
public:
    PlanetRenderPass(PlanetRenderer *renderer) : renderer_(renderer) {}
    void update() {
        auto *planet = renderer_->planet();
        PerspCameraParam param;
        PerspectiveCamera camera(param);
        GlobalPosition anchor{0, 0, 100};
        Eigen::Vector3d unit_pos = anchor.gpsToUnit();
        Eigen::Vector3d anchor_ecef = unit_pos * (anchor.altitude + planet->radius());
        // camera local frame
        const auto &local_offset = camera.relativeOrigin();
        // make sure it already align with ENU basis (often transform from slam to enu)
        const auto &local_rotation = camera.relativeAxis();
        // calculate global camera pose here
        Eigen::Matrix3d enu_basis = anchor.getENUBasis();
        Eigen::Vector3d camera_offset_ecef = enu_basis * local_offset.cast<double>();
        Eigen::Vector3d camera_pos_ecef = anchor_ecef + camera_offset_ecef;
        Eigen::Matrix3d camera_global_rotation = enu_basis * local_rotation.cast<double>();

        // get chunks need to load
        // planet->loadChunks();
    }
    void render() {
        shader_.shaderBind();

        shader_.SetUniformLocation(camera_->view().data(), MATRIX4x4, 1, "view");
        shader_.SetUniformLocation(camera_->projection().data(), MATRIX4x4, 1, "projection");

        for (i32 j = 0; j < 4; ++j) {
            i32 layer_map_sampler = shader_.allocateSamplerID();
            shader_.SetUniformLocation(&layer_map_sampler, SAMPLER2D, 1, "layer_map[" + std::to_string(j) + "]");
        }

        for (const auto &[fid, face_chunks] : chunks_) {
            for (const auto &[flatten_id, chunk] : face_chunks) {
                Eigen::Vector3f relative_offset;
                shader_.SetUniformLocation(relative_offset.data(), VECTOR3, 1, "relative_offset");
                i32 height_map_sampler = shader_.allocateSamplerID();
                shader_.SetUniformLocation(&height_map_sampler, SAMPLER2D, 1, "height_map");

                for (i32 j = 0; j < 4; ++j) {
                    i32 layer_weight_sampler = shader_.allocateSamplerID();
                    shader_.SetUniformLocation(&layer_weight_sampler, SAMPLER2D, 1,
                                               "layer_weight[" + std::to_string(j) + "]");
                }
            }
        }
        // setup uv and draw
        shader_.shaderRelease();
    }

private:
    struct ChunkInfo {
        Texture2D height_map;
        std::array<Texture2D, 4> layer_weight_map;
        bool active{true};
    };
    Shader shader_;
    std::array<Texture2D, 4> layer_map_;
    PerspectiveCamera *camera_;
    std::unordered_map<i32, std::unordered_map<TerrainChunkId, ChunkInfo>> chunks_;
    PlanetRenderer *renderer_;
};

} // namespace vernon::render

#endif
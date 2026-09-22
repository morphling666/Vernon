#include "terrain_pass.h"
#include "asset/asset_service.h"
#include "backends/OpenGL/opengl_impl.h"
#include "env.h"
#include "procedual_generator/landscape.h"
#include "scene/scene.h"

namespace vernon::render {

PlanetRenderer::PlanetRenderer(PlanetActor *actor)
    : mip_uvs_(actor->planet()->resolutionPower() + 1), mip_index_(actor->planet()->resolutionPower() + 1),
      stream_buffers_(actor->planet()->resolutionPower() + 1), index_buffers_(actor->planet()->resolutionPower() + 1),
      actor_(actor) {
    Planet *planet = actor->planet();
    u32 resolution = 1 << planet->resolutionPower();
    for (u32 level = 0; level < planet->resolutionPower() + 1; ++level) {
        u32 mip_res = resolution >> level;
        u32 grid_vert_count = (mip_res + 1) * (mip_res + 1);
        u32 skirt_vert_count = 4 * (mip_res + 1);
        u32 total_vert_count = grid_vert_count + skirt_vert_count;
        constexpr u32 floats_per_vert = 3; // u, v, skirt_drop

        mip_uvs_[level].resize(total_vert_count * floats_per_vert);
        // Grid vertices: (u, v, 0)
        for (u32 i = 0; i <= mip_res; ++i) {
            for (u32 j = 0; j <= mip_res; ++j) {
                u32 vid = i * (mip_res + 1) + j;
                mip_uvs_[level][vid * floats_per_vert] = static_cast<f32>(i) / mip_res;
                mip_uvs_[level][vid * floats_per_vert + 1] = static_cast<f32>(j) / mip_res;
                mip_uvs_[level][vid * floats_per_vert + 2] = 0.0f;
            }
        }
        // Skirt vertices: duplicate edge UVs with skirt_drop = 1
        u32 skirt_base = grid_vert_count;
        // Edge i=0 (bottom)
        for (u32 j = 0; j <= mip_res; ++j) {
            u32 vid = skirt_base + j;
            mip_uvs_[level][vid * floats_per_vert] = 0.0f;
            mip_uvs_[level][vid * floats_per_vert + 1] = static_cast<f32>(j) / mip_res;
            mip_uvs_[level][vid * floats_per_vert + 2] = 1.0f;
        }
        skirt_base += mip_res + 1;
        // Edge i=mip_res (top)
        for (u32 j = 0; j <= mip_res; ++j) {
            u32 vid = skirt_base + j;
            mip_uvs_[level][vid * floats_per_vert] = 1.0f;
            mip_uvs_[level][vid * floats_per_vert + 1] = static_cast<f32>(j) / mip_res;
            mip_uvs_[level][vid * floats_per_vert + 2] = 1.0f;
        }
        skirt_base += mip_res + 1;
        // Edge j=0 (left)
        for (u32 i = 0; i <= mip_res; ++i) {
            u32 vid = skirt_base + i;
            mip_uvs_[level][vid * floats_per_vert] = static_cast<f32>(i) / mip_res;
            mip_uvs_[level][vid * floats_per_vert + 1] = 0.0f;
            mip_uvs_[level][vid * floats_per_vert + 2] = 1.0f;
        }
        skirt_base += mip_res + 1;
        // Edge j=mip_res (right)
        for (u32 i = 0; i <= mip_res; ++i) {
            u32 vid = skirt_base + i;
            mip_uvs_[level][vid * floats_per_vert] = static_cast<f32>(i) / mip_res;
            mip_uvs_[level][vid * floats_per_vert + 1] = 1.0f;
            mip_uvs_[level][vid * floats_per_vert + 2] = 1.0f;
        }

        AttributeLayout layout;
        layout.stride = floats_per_vert * sizeof(f32);
        layout.count = total_vert_count;
        layout.attr_offset[VertexAttrTag::UV3] = 0;
        AttributeStream uv_stream{std::move(layout), mip_uvs_[level].data()};
        stream_buffers_[level].createStreamBuffer(uv_stream);

        u32 grid_idx_count = mip_res * mip_res * 2 * 3;
        u32 skirt_idx_count = 4 * mip_res * 2 * 3;
        mip_index_[level].resize(grid_idx_count + skirt_idx_count);
        // Grid triangles
        for (u32 i = 0; i < mip_res; ++i) {
            for (u32 j = 0; j < mip_res; ++j) {
                u32 linear_id = i * mip_res + j;
                mip_index_[level][linear_id * 6] = i * (mip_res + 1) + j;
                mip_index_[level][linear_id * 6 + 1] = (i + 1) * (mip_res + 1) + j;
                mip_index_[level][linear_id * 6 + 2] = i * (mip_res + 1) + j + 1;
                mip_index_[level][linear_id * 6 + 3] = i * (mip_res + 1) + j + 1;
                mip_index_[level][linear_id * 6 + 4] = (i + 1) * (mip_res + 1) + j;
                mip_index_[level][linear_id * 6 + 5] = (i + 1) * (mip_res + 1) + j + 1;
            }
        }
        // Skirt triangles: each edge has mip_res quads (2 tris each).
        // Both windings are emitted so the skirt is visible regardless of
        // view direction (effectively double-sided).
        u32 idx = grid_idx_count;
        skirt_base = grid_vert_count;
        auto emit_skirt_strip = [&](auto edgeVertexId) {
            for (u32 k = 0; k < mip_res; ++k) {
                i32 e0 = edgeVertexId(k);
                i32 e1 = edgeVertexId(k + 1);
                i32 s0 = static_cast<i32>(skirt_base + k);
                i32 s1 = static_cast<i32>(skirt_base + k + 1);
                mip_index_[level][idx++] = e0;
                mip_index_[level][idx++] = s0;
                mip_index_[level][idx++] = e1;
                mip_index_[level][idx++] = e1;
                mip_index_[level][idx++] = s0;
                mip_index_[level][idx++] = s1;
            }
            skirt_base += mip_res + 1;
        };
        // Bottom (i=0)
        emit_skirt_strip([&](u32 j) -> i32 { return static_cast<i32>(j); });
        // Top (i=mip_res)
        emit_skirt_strip([&](u32 j) -> i32 { return static_cast<i32>(mip_res * (mip_res + 1) + j); });
        // Left (j=0)
        emit_skirt_strip([&](u32 i) -> i32 { return static_cast<i32>(i * (mip_res + 1)); });
        // Right (j=mip_res)
        emit_skirt_strip([&](u32 i) -> i32 { return static_cast<i32>(i * (mip_res + 1) + mip_res); });

        IndexBuffer index_buffer{mip_index_[level].data(), mip_index_[level].size()};
        index_buffers_[level].createIndexBuffer(index_buffer);
    }
}

const StreamBufferObject &PlanetRenderer::getStreamBuffer(u32 mip_level) const { return stream_buffers_[mip_level]; }

const IndexBufferObject &PlanetRenderer::getIndexBuffer(u32 mip_level) const { return index_buffers_[mip_level]; }

PlanetRenderPass::PlanetRenderPass(RenderContext *context, PlanetRenderer *renderer)
    : RenderPass("PlanetPass"), ctx_(context), renderer_(renderer) {
    shader_.shaderInit(vernon_base_dir + "Vernon/shaders/terrain/planet.vert",
                       vernon_base_dir + "Vernon/shaders/terrain/landscape.frag");
    // layer_map_[0].createTexture(vernon_base_dir + "assets/models/cave/siEoZ_2K_Albedo.jpg");
    // layer_map_[0].createTexture(vernon_base_dir +
    //                             "assets/models/rocky_terrain_02_4k.gltf/textures/rocky_terrain_02_diff_4k.jpg");
    constexpr std::array<const char *, 5> layer_ids = {"textures/landscape/dirt", "textures/landscape/pavement",
                                                       "textures/landscape/grass", "textures/landscape/sand",
                                                       "textures/landscape/water"};
    for (usize index = 0; index < layer_ids.size(); ++index) {
        auto loaded = asset::AssetService::load<Texture2D>(layer_ids[index]);
        if (!loaded) {
            VERNON_PANIC("Failed to load planet layer '{}': {}", layer_ids[index], loaded.unwrap_err());
        }
        layer_map_[index] = *std::move(loaded).unwrap();
    }
}

void PlanetRenderPass::update(const GlobalPosition &anchor) {
    renderer_->actor()->update(anchor);
    Eigen::Matrix3d enu_basis = anchor.getENUBasis();

    enu_basis_ = enu_basis.cast<f32>();
}

void PlanetRenderPass::render() {
    glDisable(GL_CULL_FACE);
    shader_.shaderBind();
    auto camera = ctx_->scene->getActiveCamera();
    auto *planet = renderer_->actor()->planet();
    u32 leaf_lod = planet->lodNum() - 1;
    shader_.SetUniformLocation(camera->view().data(), UniformType::Matrix4, 1, "view");
    shader_.SetUniformLocation(camera->projection().data(), UniformType::Matrix4, 1, "projection");
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    shader_.SetUniformLocation(model.data(), UniformType::Matrix4, 1, "model");

    f32 radius = planet->radius();
    shader_.SetUniformLocation(&radius, UniformType::Float, 1, "planet_radius");
    shader_.SetUniformLocation(enu_basis_.data(), UniformType::Matrix3, 1, "anchor_basis");

    i32 layer_num = layer_map_.size();
    for (i32 i = 0; i < layer_num; ++i) {
        i32 layer_map_sampler = shader_.allocateSamplerID();
        shader_.SetUniformLocation(&layer_map_sampler, UniformType::Sampler2D, 1,
                                   "layer_map[" + std::to_string(i) + "]");
        layer_map_[i].bindTexture(GL_TEXTURE0 + layer_map_sampler);
    }
    i32 height_map_sampler = shader_.allocateSamplerID();
    i32 layer_weight_sampler = shader_.allocateSamplerID();
    i32 water_mask_sampler = shader_.allocateSamplerID();

    const auto &chunks = renderer_->actor()->getChunks();
    for (const auto &[lod, face_chunks] : chunks) {
        u32 mip_level = leaf_lod - lod;
        if (mip_level > planet->resolutionPower()) {
            std::cout << "warning: render lod:" << lod << std::endl;
            continue;
        }
        if (!emitters_.count(lod)) {
            // each lod share same stream buffer and index buffer
            emitters_[lod].addStreamBuffer(renderer_->getStreamBuffer(mip_level));
            emitters_[lod].setIndexBuffer(renderer_->getIndexBuffer(mip_level));
        }

        for (const auto &[fid, chunks] : face_chunks) {
            shader_.SetUniformLocation(&fid, UniformType::Int, 1, "face_id");
            for (const auto &[flatten_id, chunk] : chunks) {

                shader_.SetUniformLocation(&chunk.lod, UniformType::Int, 1, "lod");
                shader_.SetUniformLocation(&chunk.u_idx, UniformType::Int, 1, "u_idx");
                shader_.SetUniformLocation(&chunk.v_idx, UniformType::Int, 1, "v_idx");

                shader_.SetUniformLocation(&chunk.height_min, UniformType::Float, 1, "height_min");
                shader_.SetUniformLocation(&chunk.height_max, UniformType::Float, 1, "height_max");

                shader_.SetUniformLocation(chunk.chunk_center_dir.data(), UniformType::Vector3, 1, "chunk_center_dir");
                shader_.SetUniformLocation(chunk.chunk_origin.data(), UniformType::Vector3, 1, "chunk_origin");
                shader_.SetUniformLocation(&chunk.skirt_depth, UniformType::Float, 1, "skirt_depth");

                shader_.SetUniformLocation(&height_map_sampler, UniformType::Sampler2D, 1, "height_map");

                chunk.height_map.bindTexture(GL_TEXTURE0 + height_map_sampler);

                shader_.SetUniformLocation(&layer_weight_sampler, UniformType::Sampler2D, 1, "layer_weight_map");
                chunk.layer_weight_map.bindTexture(GL_TEXTURE0 + layer_weight_sampler);

                shader_.SetUniformLocation(&water_mask_sampler, UniformType::Sampler2D, 1, "water_mask_map");
                chunk.water_mask_map.bindTexture(GL_TEXTURE0 + water_mask_sampler);

                std::vector<ShaderInput> inputs(1);
                inputs[0] = ShaderInput{VertexAttrTag::UV3, 0, 1};
                emitters_[lod].bindVertexAttrs(shader_.getProgramID(), inputs);
                emitters_[lod].drawCall(DrawMode::Triangles);
            }
        }
    }

    // release shader
    shader_.shaderRelease();
    glEnable(GL_CULL_FACE);
}

} // namespace vernon::render
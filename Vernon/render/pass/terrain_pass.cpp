#include "terrain_pass.h"
#include "env.h"
#include "geometry/surface_mesh/mesh_manager.h"
#include "procedual_generator/landscape.h"
#include "render/render_pass.h"
#include "render/renderer.h"
#include "render/shader.h"
#include "render/texture.h"
#include "scene/scene.h"
#include <vector>

namespace vernon::render {

PlanetRenderer::PlanetRenderer(Planet *planet)
    : planet_(planet), mip_uvs_(planet->resolutionPower()), mip_index_(planet->resolutionPower()),
      stream_buffers_(planet->resolutionPower()), index_buffers_(planet->resolutionPower()) {
    u32 resolution = 1 << planet->resolutionPower();
    for (u32 level = 0; level < planet->resolutionPower(); ++level) {
        u32 mip_res = resolution >> level;
        // vertex is [mip_res+1,mip_res+1], uv have 2 element
        mip_uvs_[level].resize((mip_res + 1) * (mip_res + 1) * 2);
        for (u32 i = 0; i <= mip_res; ++i) {
            for (u32 j = 0; j <= mip_res; ++j) {
                u32 linear_id = i * (mip_res + 1) + j;
                mip_uvs_[level][linear_id * 2] = static_cast<f32>(i) / mip_res;
                mip_uvs_[level][linear_id * 2 + 1] = static_cast<f32>(j) / mip_res;
            }
        }
        AttributeLayout layout;
        layout.stride = 2 * sizeof(f32);
        layout.count = mip_uvs_[level].size() / 2;
        layout.attr_offset[VertexAttrTag::UV2] = 0;
        AttributeStream uv_stream{std::move(layout), mip_uvs_[level].data()};
        stream_buffers_[level].createStreamBuffer(uv_stream);
        // mip_res*mip_res*2 triangles, each triangle have 3 index
        mip_index_[level].resize(mip_res * mip_res * 2 * 3);
        for (u32 i = 0; i < mip_res; ++i) {
            for (u32 j = 0; j < mip_res; ++j) {
                u32 linear_id = i * mip_res + j;
                // left top triangle
                mip_index_[level][linear_id * 6] = i * (mip_res + 1) + j;
                mip_index_[level][linear_id * 6 + 1] = (i + 1) * (mip_res + 1) + j;
                mip_index_[level][linear_id * 6 + 2] = i * (mip_res + 1) + j + 1;
                // right bottom triangle
                mip_index_[level][linear_id * 6 + 3] = i * (mip_res + 1) + j + 1;
                mip_index_[level][linear_id * 6 + 4] = (i + 1) * (mip_res + 1) + j;
                mip_index_[level][linear_id * 6 + 5] = (i + 1) * (mip_res + 1) + j + 1;
            }
        }
        IndexBuffer index_buffer{mip_index_[level].data(), mip_index_[level].size()};
        index_buffers_[level].createIndexBuffer(index_buffer);
    }
}

void PlanetRenderer::submit(RenderContext *ctx, const GlobalPosition &anchor, RenderCommandQueue &queue) {
    // get chunks need to load
    RenderCommand cmd;
}

const StreamBufferObject &PlanetRenderer::getStreamBuffer(u32 mip_level) const { return stream_buffers_[mip_level]; }

const IndexBufferObject &PlanetRenderer::getIndexBuffer(u32 mip_level) const { return index_buffers_[mip_level]; }

PlanetRenderPass::PlanetRenderPass(RenderContext *context, PlanetRenderer *renderer)
    : RenderPass("PlanetPass"), ctx_(context), renderer_(renderer) {
    shader_.shaderInit(vernon_base_dir + "shaders/terrain/landscape.vert",
                       vernon_base_dir + "shaders/terrain/landscape.frag");
    layer_map_[0].createTexture(vernon_base_dir + "assets/models/cave/siEoZ_2K_Albedo.jpg");
    // layer_map_[0].createTexture(vernon_base_dir +
    //                             "assets/models/rocky_terrain_02_4k.gltf/textures/rocky_terrain_02_diff_4k.jpg");
}

void PlanetRenderPass::update(const GlobalPosition &anchor) {
    auto *planet = renderer_->planet();
    auto camera = ctx_->scene->getActiveCamera();
    Eigen::Vector3d unit_pos = anchor.gpsToUnit();
    Eigen::Vector3d anchor_ecef = unit_pos * (anchor.altitude + planet->radius());
    // camera local frame
    const auto &local_offset = camera->relativeOrigin();
    // make sure it already align with ENU basis (often transform from slam to enu)
    const auto &local_rotation = camera->relativeAxis();
    // calculate global camera pose here
    Eigen::Matrix3d enu_basis = anchor.getENUBasis();
    Eigen::Vector3d camera_offset_ecef = enu_basis * local_offset.cast<double>();
    Eigen::Vector3d camera_pos_ecef = anchor_ecef + camera_offset_ecef;
    Eigen::Matrix3d camera_global_rotation = enu_basis * local_rotation.cast<double>();

    // get chunks need to load
    u32 leaf_lod = planet->lodNum() - 1;
    auto [fid, m_idx, n_idx] = Planet::mapToTile(unit_pos, leaf_lod);
    const TerrainChunk &chunk = planet->loadChunk(fid, leaf_lod, m_idx, n_idx);
    /// TODO:fix flatten id
    u64 flat_id = 0;
    // quantize
    f32 height_min = chunk.height_map.minCoeff();
    f32 height_max = chunk.height_map.maxCoeff();
    f32 height_range = height_max - height_min;
    u32 size = chunk.height_map.rows() * chunk.height_map.cols();
    std::vector<u8> height_map_u8(size);
    for (u32 i = 0; i < size; ++i) {
        u32 m_idx = i / chunk.height_map.cols();
        u32 n_idx = i % chunk.height_map.cols();
        height_map_u8[i] = std::clamp<f32>((chunk.height_map(m_idx, n_idx) - height_min) / height_range, 0, 1) * 255;
    }
    /// TODO: fix relative_offset, calculate offset between anchor and chunk, use 0 as test
    chunks_[fid][flat_id].relative_offset.setZero();
    chunks_[fid][flat_id].chunk_size = static_cast<f32>(planet->getChunkSize(leaf_lod));
    chunks_[fid][flat_id].height_min = height_min;
    chunks_[fid][flat_id].height_max = height_max;

    GLTexImage2D tex_img;
    tex_img.format = GL_RED;
    tex_img.internalformat = GL_R8;
    tex_img.size = {static_cast<i32>(chunk.height_map.rows()), static_cast<i32>(chunk.height_map.cols())};
    chunks_[fid][flat_id].height_map.createTexture(tex_img,
                                                   {{GL_TEXTURE_WRAP_S, GL_REPEAT},
                                                    {GL_TEXTURE_WRAP_T, GL_REPEAT},
                                                    {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                                                    {GL_TEXTURE_MAG_FILTER, GL_LINEAR}},
                                                   height_map_u8.data());

    enu_basis_ = enu_basis.cast<f32>();
    std::cout << "chunk_size=" << chunks_[fid][flat_id].chunk_size << std::endl;
    std::cout << "height_min=" << height_min << std::endl;
    std::cout << "height_max=" << height_max << std::endl;
    std::cout << "enu_basis=" << enu_basis_ << std::endl;

    std::cout << "view=" << camera->view() << std::endl;
    std::cout << "projection=" << camera->projection() << std::endl;
    // always use 0 now
    u32 mip_level = 0;
    emitter_.addStreamBuffer(renderer_->getStreamBuffer(mip_level));
    emitter_.setIndexBuffer(renderer_->getIndexBuffer(mip_level));
}

void PlanetRenderPass::render() {
    shader_.shaderBind();
    auto camera = ctx_->scene->getActiveCamera();
    shader_.SetUniformLocation(camera->view().data(), MATRIX4x4, 1, "view");
    shader_.SetUniformLocation(camera->projection().data(), MATRIX4x4, 1, "projection");
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    shader_.SetUniformLocation(model.data(), MATRIX4x4, 1, "model");

    shader_.SetUniformLocation(enu_basis_.data(), MATRIX3x3, 1, "enu_basis");

    for (const auto &[fid, face_chunks] : chunks_) {
        for (const auto &[flatten_id, chunk] : face_chunks) {
            shader_.SetUniformLocation(chunk.relative_offset.data(), VECTOR3, 1, "relative_offset");

            shader_.SetUniformLocation(&chunk.chunk_size, SCALAR_FLOAT, 1, "chunk_size");
            shader_.SetUniformLocation(&chunk.height_min, SCALAR_FLOAT, 1, "height_min");
            shader_.SetUniformLocation(&chunk.height_max, SCALAR_FLOAT, 1, "height_max");

            i32 height_map_sampler = shader_.allocateSamplerID();
            shader_.SetUniformLocation(&height_map_sampler, SAMPLER2D, 1, "height_map");

            chunk.height_map.bindTexture(GL_TEXTURE0 + height_map_sampler);
            // for (i32 j = 0; j < 4; ++j) {
            //     i32 layer_weight_sampler = shader_.allocateSamplerID();
            //     shader_.SetUniformLocation(&layer_weight_sampler, SAMPLER2D, 1,
            //                                "layer_weight[" + std::to_string(j) + "]");
            // }
        }
    }

    i32 layer_num = 1;
    for (i32 i = 0; i < layer_num; ++i) {
        i32 layer_map_sampler = shader_.allocateSamplerID();
        shader_.SetUniformLocation(&layer_map_sampler, SAMPLER2D, 1, "layer_map[" + std::to_string(i) + "]");
        layer_map_[i].bindTexture(GL_TEXTURE0 + layer_map_sampler);
    }

    std::vector<ShaderInput> inputs(1);
    inputs[0] = ShaderInput{VertexAttrTag::UV2, 0, 1};
    emitter_.bindVertexAttrs(shader_.getProgramID(), inputs);
    emitter_.drawCall(DrawMode::Triangles);
    // setup uv and draw
    shader_.shaderRelease();
}

} // namespace vernon::render
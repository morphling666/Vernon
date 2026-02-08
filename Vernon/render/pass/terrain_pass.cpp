#include "terrain_pass.h"
#include "geometry/surface_mesh/mesh_manager.h"
#include "procedual_generator/landscape.h"
#include "scene/scene.h"

namespace vernon::render {

PlanetRenderPass::PlanetRenderPass(RenderContext *context, Planet *planet)
    : RenderPass("PlanetPass"), ctx_(context), planet_(planet), mip_uvs_(planet->resolutionPower()),
      mip_index_(planet->resolutionPower()) {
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
        layout.stride = 2;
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
        IndexBuffer index_buffer{mip_index_[level].data(), mip_res * mip_res * 2};
        index_buffers_[level].createIndexBuffer(index_buffer);
    }
}

void PlanetRenderPass::update(const GlobalPosition &anchor) {
    auto camera = ctx_->scene->getActiveCamera();
    Eigen::Vector3d unit_pos = anchor.gpsToUnit();
    Eigen::Vector3d anchor_ecef = unit_pos * (anchor.altitude + planet_->radius());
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
    u32 leaf_lod = planet_->lodNum() - 1;
    auto [fid, m_idx, n_idx] = Planet::mapToTile(unit_pos, leaf_lod);
    const TerrainChunk &chunk = planet_->loadChunk(fid, leaf_lod, m_idx, n_idx);
    u64 flat_id = 0;
    chunks_[fid][flat_id].height_map.createTexture((uint8_t *)chunk.height_map.data(),
                                                   chunk.height_map.rows() * chunk.height_map.cols());
}

void PlanetRenderPass::render() {
    shader_.shaderBind();
    auto camera = ctx_->scene->getActiveCamera();
    shader_.SetUniformLocation(camera->view().data(), MATRIX4x4, 1, "view");
    shader_.SetUniformLocation(camera->projection().data(), MATRIX4x4, 1, "projection");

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

} // namespace vernon::render
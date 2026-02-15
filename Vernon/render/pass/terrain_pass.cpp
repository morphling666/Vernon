#include "terrain_pass.h"
#include "env.h"
#include "procedual_generator/landscape.h"
#include "render/render_pass.h"
#include "render/renderer.h"
#include "render/shader.h"
#include "render/texture.h"
#include "scene/scene.h"
#include <unordered_map>
#include <vector>

namespace vernon::render {

PlanetRenderer::PlanetRenderer(Planet *planet)
    : planet_(planet), mip_uvs_(planet->resolutionPower() + 1), mip_index_(planet->resolutionPower() + 1),
      stream_buffers_(planet->resolutionPower() + 1), index_buffers_(planet->resolutionPower() + 1) {
    u32 resolution = 1 << planet->resolutionPower();
    for (u32 level = 0; level < planet->resolutionPower() + 1; ++level) {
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

TerrainCameraParam calculateTerrainCameraParam(const PerspectiveCamera &camera, const Eigen::Vector3d &anchor_ecef,
                                               const Eigen::Matrix3d &enu_basis) {
    TerrainCameraParam param;
    Frustum3d region;
    f64 fov = camera.fov();
    f64 near_z = camera.zNear();
    f64 far_z = camera.zFar();
    f64 half_h = far_z * std::tan(fov * 0.5);
    f64 aspect = camera.width() / camera.height();
    f64 half_w = half_h * aspect;
    // camera local frame
    const auto &local_offset = camera.relativeOrigin();
    // make sure it already align with ENU basis (often transform from slam to enu)
    const auto &local_rotation = camera.relativeAxis();
    // calculate global camera pose here
    Eigen::Vector3d camera_offset_ecef = enu_basis * local_offset.cast<double>();
    Eigen::Vector3d camera_pos_ecef = anchor_ecef + camera_offset_ecef;
    Eigen::Matrix3d camera_global_rotation = enu_basis * local_rotation.cast<double>();

    Eigen::Vector3d dir = -camera_global_rotation.col(2);
    Eigen::Vector3d u = -camera_global_rotation.col(0);
    Eigen::Vector3d v = camera_global_rotation.col(1);

    Eigen::Vector3d far_dist = far_z * dir;
    const Eigen::Vector3d &position = camera_pos_ecef;

    region.near_plane = {position + near_z * dir, -dir};
    region.far_plane = {position + far_z * dir, dir};
    region.right_plane = {position, -v.cross(far_dist - half_w * u)};
    region.left_plane = {position, v.cross(far_dist + half_w * u)};
    region.top_plane = {position, -u.cross(far_dist + half_h * v)};
    region.bottom_plane = {position, u.cross(far_dist - half_h * v)};
    // corner position
    f64 near_half_h = near_z * std::tan(fov * 0.5);
    f64 near_half_w = near_half_h * aspect;
    // near 4 corner position
    Eigen::Vector3d near_middle = position + near_z * dir;
    Eigen::Vector3d near_left_middle = near_middle + near_half_w * u;
    Eigen::Vector3d near_right_middle = near_middle - near_half_w * u;
    region.near_left_bottom = near_left_middle - near_half_h * v;
    region.near_left_top = near_left_middle + near_half_h * v;
    region.near_right_bottom = near_right_middle - near_half_h * v;
    region.near_right_top = near_right_middle + near_half_h * v;
    // far 4 corner position
    Eigen::Vector3d far_middle = position + far_z * dir;
    Eigen::Vector3d far_left_middle = far_middle + half_w * u;
    Eigen::Vector3d far_right_middle = far_middle - half_w * u;
    region.far_left_bottom = far_left_middle - half_h * v;
    region.far_left_top = far_left_middle + half_h * v;
    region.far_right_bottom = far_right_middle - half_h * v;
    region.far_right_top = far_right_middle + half_h * v;

    param.frustum = std::move(region);
    param.fov = fov;
    param.position_ecef = std::move(camera_pos_ecef);
    param.rotation_ecef = std::move(camera_global_rotation);
    param.screen_width = camera.width();
    param.screen_height = camera.height();
    // std::cout << "fov=" << param.fov << std::endl;
    // std::cout << "local rot=" << local_rotation << std::endl;
    // std::cout << "position_ecef=" << param.position_ecef << std::endl;
    // std::cout << "rotation_ecef=" << param.rotation_ecef << std::endl;
    // std::cout << "screen_width=" << param.screen_width << std::endl;
    // std::cout << "screen_height=" << param.screen_height << std::endl;
    return param;
}

PlanetRenderPass::PlanetRenderPass(RenderContext *context, PlanetRenderer *renderer)
    : RenderPass("PlanetPass"), ctx_(context), renderer_(renderer) {
    shader_.shaderInit(vernon_base_dir + "shaders/terrain/planet.vert",
                       vernon_base_dir + "shaders/terrain/landscape.frag");
    // layer_map_[0].createTexture(vernon_base_dir + "assets/models/cave/siEoZ_2K_Albedo.jpg");
    layer_map_[0].createTexture(vernon_base_dir +
                                "assets/models/rocky_terrain_02_4k.gltf/textures/rocky_terrain_02_diff_4k.jpg");
}

void PlanetRenderPass::update(const GlobalPosition &anchor) {
    chunks_.clear();
    auto *planet = renderer_->planet();
    auto camera = ctx_->scene->getActiveCamera();
    auto *persp_camera = dynamic_cast<PerspectiveCamera *>(camera.get());
    Eigen::Vector3d unit_pos = anchor.gpsToUnit();
    Eigen::Vector3d anchor_ecef = unit_pos * (anchor.altitude + planet->radius());
    Eigen::Matrix3d enu_basis = anchor.getENUBasis();

    // get chunks need to load
    u32 leaf_lod = planet->lodNum() - 1;
    camera_param_ = calculateTerrainCameraParam(*persp_camera, anchor_ecef, enu_basis);
    auto [fid, u_idx, v_idx] = Planet::mapToTile(camera_param_.position_ecef, leaf_lod);
    // std::cout << "camera_pos idx, fid=" << fid << ",leaf_lod=" << leaf_lod << ",u=" << u_idx << ",v=" << v_idx
    //           << std::endl;
    std::unordered_map<u32, std::vector<TerrainChunkId>> chunks;
    // chunks[fid].emplace_back(planet->getChunkFlattenId(fid, utils::QuadNodeIndex{leaf_lod, u_idx, v_idx}));
    planet->regionSelection(camera_param_, chunks);

    for (const auto &[fid, chunk_ids] : chunks) {
        for (const auto &flatten_id : chunk_ids) {
            auto index = planet->getChunkIndex(fid, flatten_id);
            const TerrainChunk &chunk = planet->loadChunk(fid, index);
            // std::cout << "chunk idx, fid=" << fid << ",lod=" << index.lod << ",u=" << index.u_idx
            //           << ",v=" << index.v_idx << std::endl;
            // quantize
            f32 height_min = chunk.height_map.minCoeff();
            f32 height_max = chunk.height_map.maxCoeff();
            f32 height_range = height_max - height_min;
            if (std::abs(height_range) < 1e-6) {
                // avoid divide zero
                height_range = 1e-6;
            }
            u32 size = chunk.height_map.rows() * chunk.height_map.cols();
            std::vector<u8> height_map_u8(size);
            for (u32 i = 0; i < size; ++i) {
                u32 u_idx = i / chunk.height_map.cols();
                u32 v_idx = i % chunk.height_map.cols();
                height_map_u8[i] =
                    std::clamp<f32>((chunk.height_map(u_idx, v_idx) - height_min) / height_range, 0, 1) * 255;
            }
            // Eigen::Vector3d center = planet->getChunkCenter(fid, index);
            // Eigen::Vector3f offset = (enu_basis.transpose() * (center - anchor_ecef)).cast<f32>();
            // Eigen::Matrix3f chunk_local_to_anchor =
            //     (enu_basis.transpose() * GlobalPosition::getENUBasisFromDirection(center)).cast<f32>();
            // chunks_[index.lod][fid][flatten_id].relative_offset = std::move(offset);
            // chunks_[index.lod][fid][flatten_id].local_to_anchor =
            //     utils::Reorthonormalize<f32, 3>(chunk_local_to_anchor);
            // chunks_[index.lod][fid][flatten_id].chunk_size = static_cast<f32>(planet->getChunkSize(index.lod));
            chunks_[index.lod][fid][flatten_id].height_min = height_min;
            chunks_[index.lod][fid][flatten_id].height_max = height_max;

            chunks_[index.lod][fid][flatten_id].lod = index.lod;
            chunks_[index.lod][fid][flatten_id].u_idx = index.u_idx;
            chunks_[index.lod][fid][flatten_id].v_idx = index.v_idx;

            GLTexImage2D tex_img;
            tex_img.format = GL_RED;
            tex_img.internalformat = GL_R8;
            tex_img.size = {static_cast<i32>(chunk.height_map.rows()), static_cast<i32>(chunk.height_map.cols())};
            chunks_[index.lod][fid][flatten_id].height_map.createTexture(
                tex_img,
                {{GL_TEXTURE_WRAP_S, GL_REPEAT},
                 {GL_TEXTURE_WRAP_T, GL_REPEAT},
                 {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                 {GL_TEXTURE_MAG_FILTER, GL_LINEAR}},
                height_map_u8.data());
            // std::cout << "center=" << center << std::endl;
            //  std::cout << "rows=" << chunk.height_map.rows() << std::endl;
            //  std::cout << "cols=" << chunk.height_map.cols() << std::endl;
            //  std::cout << "height_min=" << height_min << std::endl;
            //  std::cout << "height_max=" << height_max << std::endl;
        }
    }

    enu_basis_ = enu_basis.cast<f32>();
    anchor_dir_ = unit_pos.cast<f32>().normalized();
    anchor_height_ = anchor.altitude;
    // std::cout << "enu_basis=" << enu_basis_ << std::endl;

    // std::cout << "view=" << camera->view() << std::endl;
    // std::cout << "projection=" << camera->projection() << std::endl;
}

void PlanetRenderPass::render() {
    shader_.shaderBind();
    auto camera = ctx_->scene->getActiveCamera();
    auto *planet = renderer_->planet();
    u32 leaf_lod = planet->lodNum() - 1;
    shader_.SetUniformLocation(camera->view().data(), MATRIX4x4, 1, "view");
    shader_.SetUniformLocation(camera->projection().data(), MATRIX4x4, 1, "projection");
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    shader_.SetUniformLocation(model.data(), MATRIX4x4, 1, "model");

    f32 radius = planet->radius();
    shader_.SetUniformLocation(&radius, SCALAR_FLOAT, 1, "planet_radius");
    shader_.SetUniformLocation(enu_basis_.data(), MATRIX3x3, 1, "anchor_basis");
    shader_.SetUniformLocation(anchor_dir_.data(), VECTOR3, 1, "anchor_dir");
    shader_.SetUniformLocation(&anchor_height_, SCALAR_FLOAT, 1, "anchor_height");

    i32 layer_num = 1;
    for (i32 i = 0; i < layer_num; ++i) {
        i32 layer_map_sampler = shader_.allocateSamplerID();
        shader_.SetUniformLocation(&layer_map_sampler, SAMPLER2D, 1, "layer_map[" + std::to_string(i) + "]");
        layer_map_[i].bindTexture(GL_TEXTURE0 + layer_map_sampler);
    }
    i32 height_map_sampler = shader_.allocateSamplerID();

    for (const auto &[lod, face_chunks] : chunks_) {
        u32 mip_level = leaf_lod - lod;
        if (mip_level > planet->resolutionPower()) {
            std::cout << "warning: render lod:" << lod << std::endl;
            continue;
        }

        emitter_.addStreamBuffer(renderer_->getStreamBuffer(mip_level));
        emitter_.setIndexBuffer(renderer_->getIndexBuffer(mip_level));

        for (const auto &[fid, chunks] : face_chunks) {
            shader_.SetUniformLocation(&fid, SCALAR_INT, 1, "face_id");
            for (const auto &[flatten_id, chunk] : chunks) {

                shader_.SetUniformLocation(&chunk.lod, SCALAR_INT, 1, "lod");
                shader_.SetUniformLocation(&chunk.u_idx, SCALAR_INT, 1, "u_idx");
                shader_.SetUniformLocation(&chunk.v_idx, SCALAR_INT, 1, "v_idx");

                shader_.SetUniformLocation(&chunk.height_min, SCALAR_FLOAT, 1, "height_min");
                shader_.SetUniformLocation(&chunk.height_max, SCALAR_FLOAT, 1, "height_max");

                shader_.SetUniformLocation(&height_map_sampler, SAMPLER2D, 1, "height_map");

                chunk.height_map.bindTexture(GL_TEXTURE0 + height_map_sampler);
                // for (i32 j = 0; j < 4; ++j) {
                //     i32 layer_weight_sampler = shader_.allocateSamplerID();
                //     shader_.SetUniformLocation(&layer_weight_sampler, SAMPLER2D, 1,
                //                                "layer_weight[" + std::to_string(j) + "]");
                // }
                std::vector<ShaderInput> inputs(1);
                inputs[0] = ShaderInput{VertexAttrTag::UV2, 0, 1};
                emitter_.bindVertexAttrs(shader_.getProgramID(), inputs);
                emitter_.drawCall(DrawMode::Triangles);
            }
        }
        emitter_.clear();
    }

    // release shader
    shader_.shaderRelease();
}

} // namespace vernon::render
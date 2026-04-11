#include "terrain_pass.h"
#include "env.h"
#include "scene/scene.h"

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

const StreamBufferObject &PlanetRenderer::getStreamBuffer(u32 mip_level) const { return stream_buffers_[mip_level]; }

const IndexBufferObject &PlanetRenderer::getIndexBuffer(u32 mip_level) const { return index_buffers_[mip_level]; }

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
}

void PlanetRenderPass::render() {
    shader_.shaderBind();
    auto camera = ctx_->scene->getActiveCamera();
    auto *planet = renderer_->planet();
    u32 leaf_lod = planet->lodNum() - 1;
    shader_.SetUniformLocation(camera->view().data(), UniformType::Matrix4, 1, "view");
    shader_.SetUniformLocation(camera->projection().data(), UniformType::Matrix4, 1, "projection");
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    shader_.SetUniformLocation(model.data(), UniformType::Matrix4, 1, "model");

    f32 radius = planet->radius();
    shader_.SetUniformLocation(&radius, UniformType::Float, 1, "planet_radius");
    shader_.SetUniformLocation(enu_basis_.data(), UniformType::Matrix3, 1, "anchor_basis");
    shader_.SetUniformLocation(anchor_dir_.data(), UniformType::Vector3, 1, "anchor_dir");
    shader_.SetUniformLocation(&anchor_height_, UniformType::Float, 1, "anchor_height");

    i32 layer_num = 1;
    for (i32 i = 0; i < layer_num; ++i) {
        i32 layer_map_sampler = shader_.allocateSamplerID();
        shader_.SetUniformLocation(&layer_map_sampler, UniformType::Sampler2D, 1,
                                   "layer_map[" + std::to_string(i) + "]");
        layer_map_[i].bindTexture(GL_TEXTURE0 + layer_map_sampler);
    }
    i32 height_map_sampler = shader_.allocateSamplerID();

    for (const auto &[lod, face_chunks] : chunks_) {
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

                shader_.SetUniformLocation(&height_map_sampler, UniformType::Sampler2D, 1, "height_map");

                chunk.height_map.bindTexture(GL_TEXTURE0 + height_map_sampler);
                // for (i32 j = 0; j < 4; ++j) {
                //     i32 layer_weight_sampler = shader_.allocateSamplerID();
                //     shader_.SetUniformLocation(&layer_weight_sampler, SAMPLER2D, 1,
                //                                "layer_weight[" + std::to_string(j) + "]");
                // }
                std::vector<ShaderInput> inputs(1);
                inputs[0] = ShaderInput{VertexAttrTag::UV2, 0, 1};
                emitters_[lod].bindVertexAttrs(shader_.getProgramID(), inputs);
                emitters_[lod].drawCall(DrawMode::Triangles);
            }
        }
    }

    // release shader
    shader_.shaderRelease();
}

} // namespace vernon::render
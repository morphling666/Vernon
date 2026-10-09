#include "planet_actor.h"
#include "component/mesh_component.h"
#include "env.h"
#include "gltf_adaptor.h"
#include "scene.h"

#include <unordered_map>

namespace vernon {

namespace {

struct TerrainMeshAssetSpec {
    const char *file_name;
    f32 standard_extent_m;
};

const TerrainMeshAssetSpec *terrainMeshAssetSpec(const std::string &label) {
    static const std::unordered_map<std::string, TerrainMeshAssetSpec> specs = {
        {"building", {"simple_cottage.glb", 12.0F}},
        {"house", {"simple_cottage.glb", 12.0F}},
        {"tree", {"tree_large_round_a.glb", 10.0F}},
        {"plant", {"grass_patch_a.glb", 1.5F}},
        {"tree_large_round_a", {"tree_large_round_a.glb", 10.0F}},
        {"tree_large_pine_b", {"tree_large_pine_b.glb", 12.0F}},
        {"tree_small_sapling_c", {"tree_small_sapling_c.glb", 4.0F}},
        {"rock_small_a", {"rock_small_a.glb", 0.8F}},
        {"rock_medium_b", {"rock_medium_b.glb", 1.8F}},
        {"rock_stack_c", {"rock_stack_c.glb", 2.4F}},
        {"flower_red_single", {"flower_red_single.glb", 0.45F}},
        {"flower_yellow_single", {"flower_yellow_single.glb", 0.45F}},
        {"flower_blue_single", {"flower_blue_single.glb", 0.45F}},
        {"grass_patch_a", {"grass_patch_a.glb", 1.2F}},
        {"grass_patch_b", {"grass_patch_b.glb", 1.2F}},
        {"wooden_bench", {"wooden_bench.glb", 2.0F}},
        {"lamp_round_top", {"lamp_round_top.glb", 4.0F}},
        {"wooden_direction_sign", {"wooden_direction_sign.glb", 2.2F}},
        {"low_fence_segment", {"low_fence_segment.glb", 3.0F}},
        {"hedge_segment", {"hedge_segment.glb", 3.0F}},
        {"reeds_cluster", {"reeds_cluster.glb", 1.4F}},
        {"creature_nest", {"creature_nest.glb", 1.0F}},
        {"simple_cottage", {"simple_cottage.glb", 5.0F}},
        {"cubit_center", {"cubit_center.glb", 16.0F}},
        {"friendly_ruin_arch", {"friendly_ruin_arch.glb", 4.5F}},
        {"glow_crystal_cluster", {"glow_crystal_cluster.glb", 1.8F}},
        {"small_portal_stone", {"small_portal_stone.glb", 3.0F}},
    };
    const auto iter = specs.find(label);
    return iter != specs.end() ? &iter->second : nullptr;
}

std::string terrainMeshFileName(const std::string &label) {
    const auto *spec = terrainMeshAssetSpec(label);
    if (spec != nullptr) {
        return spec->file_name;
    }
    return label + ".glb";
}

f32 terrainMeshBaseScale(const std::string &label, const Eigen::Vector3f &aabb_size) {
    constexpr f32 k_min_source_extent_m = 1e-4F;
    const auto *spec = terrainMeshAssetSpec(label);
    if (spec == nullptr) {
        return 1.0F;
    }
    const f32 source_extent = aabb_size.maxCoeff();
    if (source_extent <= k_min_source_extent_m) {
        return 1.0F;
    }
    return spec->standard_extent_m / source_extent;
}

} // namespace

PlanetActor::PlanetActor(Planet *planet, Scene *scene) : planet_(planet), scene_(scene) {}

const PlanetActor::ChunkMap &PlanetActor::getChunks() const { return chunks_; }

void PlanetActor::setChunkSelectionOverride(ChunkSelection chunks) { chunk_selection_override_ = std::move(chunks); }

void PlanetActor::clearChunkSelectionOverride() { chunk_selection_override_.clear(); }

void PlanetActor::update(const GlobalPosition &anchor) {
    chunks_.clear();
    auto camera = scene_->getActiveCamera();
    auto *persp_camera = dynamic_cast<PerspectiveCamera *>(camera.get());
    Eigen::Vector3d unit_pos = anchor.gpsToUnit();
    Eigen::Vector3d anchor_ecef = unit_pos * (anchor.altitude + planet_->radius());
    enu_basis_ = anchor.getENUBasis();
    anchor_ecef_ = anchor_ecef;

    camera_param_ = calculateTerrainCameraParam(*persp_camera, anchor_ecef, enu_basis_);
    std::unordered_map<u32, std::vector<TerrainChunkId>> chunks;
    if (chunk_selection_override_.empty()) {
        planet_->regionSelection(camera_param_, chunks);
    } else {
        for (const auto &[fid, index] : chunk_selection_override_) {
            chunks[fid].emplace_back(planet_->getChunkFlattenId(fid, index));
        }
    }

    planet_->regionSelection(camera_param_, chunks);
    // bake ancestors
    std::cout << "bake ancestors" << std::endl;
    for (auto &[fid, indices] : chunks) {
        std::vector<utils::QuadNodeIndex> visible;
        for (const auto &flatten_id : indices) {
            visible.emplace_back(planet_->getChunkIndex(fid, flatten_id));
        }
        auto *landscape = planet_->getLandscape(fid);
        if (landscape == nullptr) {
            continue;
        }
        auto fid_baked = landscape->bakeAncestors(visible);
    }
    std::cout << "bake ancestors end" << std::endl;

    for (const auto &[fid, chunk_ids] : chunks) {
        for (const auto &flatten_id : chunk_ids) {
            auto index = planet_->getChunkIndex(fid, flatten_id);
            std::cout << "chunk idx, fid=" << fid << ",lod=" << index.lod << ",u=" << index.u_idx
                      << ",v=" << index.v_idx << std::endl;
            // if (index.lod != 13) {
            //     continue;
            // }
            const TerrainChunk &chunk = planet_->loadChunk(fid, index);
            std::cout << "spawn mesh" << std::endl;
            spawnMeshes(fid, index, chunk);
            // quantize
            f32 height_min = chunk.height_map.minCoeff();
            f32 height_max = chunk.height_map.maxCoeff();
            f32 height_range = height_max - height_min;
            if (std::abs(height_range) < 1e-6) {
                // avoid divide zero
                height_range = 1e-6;
            }
            u32 rows = chunk.height_map.rows();
            u32 cols = chunk.height_map.cols();
            Eigen::MatrixX<u8> height_map_u8 = Eigen::MatrixX<u8>::Zero(rows, cols);
            for (u32 u_idx = 0; u_idx < rows; ++u_idx) {
                for (u32 v_idx = 0; v_idx < cols; ++v_idx) {
                    height_map_u8(u_idx, v_idx) =
                        std::clamp<f32>((chunk.height_map(u_idx, v_idx) - height_min) / height_range, 0, 1) * 255;
                }
            }
            render::Texture2DDescriptor descriptor;
            descriptor.format = render::TextureFormat::R8UNorm;
            descriptor.size = {rows, cols};
            descriptor.mip_levels = render::maximumTextureMipLevels(descriptor.size);
            descriptor.usage = render::TextureUsage::Sampled | render::TextureUsage::TransferSource |
                               render::TextureUsage::TransferDestination;
            render::SamplerDescriptor2D sampler;
            sampler.address_modes = {render::SamplerAddressMode::ClampToEdge, render::SamplerAddressMode::ClampToEdge};
            // create heightmap
            chunks_[index.lod][fid][flatten_id].height_map.createTexture(
                descriptor, height_map_u8.data(), render::TextureDataFormat::R, render::TextureDataType::UInt8, sampler,
                descriptor.mip_levels > 1);
            // create mask map
            Eigen::MatrixX<u8> water_mask = chunk.layer_weight.block(4, 0, 1, rows * cols);
            chunks_[index.lod][fid][flatten_id].water_mask_map.createTexture(
                descriptor, water_mask.data(), render::TextureDataFormat::R, render::TextureDataType::UInt8, sampler,
                descriptor.mip_levels > 1);
            // create layer weight map
            Eigen::MatrixX<u8> layer_weight = chunk.layer_weight.block(0, 0, 4, rows * cols);
            descriptor.format = render::TextureFormat::RGBA8UNorm;
            chunks_[index.lod][fid][flatten_id].layer_weight_map.createTexture(
                descriptor, layer_weight.data(), render::TextureDataFormat::RGBA, render::TextureDataType::UInt8,
                sampler, descriptor.mip_levels > 1);
            chunks_[index.lod][fid][flatten_id].height_min = height_min;
            chunks_[index.lod][fid][flatten_id].height_max = height_max;

            chunks_[index.lod][fid][flatten_id].lod = index.lod;
            chunks_[index.lod][fid][flatten_id].u_idx = index.u_idx;
            chunks_[index.lod][fid][flatten_id].v_idx = index.v_idx;

            // Double-precision per-chunk origin to eliminate float jitter.
            // Absorbs the large (dir - anchor_dir)*R subtraction on the CPU so
            // the GPU only sees small offsets relative to the chunk center.
            f64 tiles_d = static_cast<f64>(1 << index.lod);
            f64 a = ((index.u_idx + 0.5) / tiles_d) * 2.0 - 1.0;
            f64 b = ((index.v_idx + 0.5) / tiles_d) * 2.0 - 1.0;
            Eigen::Vector3d center_dir = planet_->cubeFaceToXYZ<f64>(fid, a, b).normalized();
            Eigen::Vector3d center_ecef = center_dir * planet_->radius();
            Eigen::Vector3f chunk_origin = (enu_basis_.transpose() * (center_ecef - anchor_ecef)).cast<float>();
            chunks_[index.lod][fid][flatten_id].chunk_center_dir = center_dir.cast<float>().normalized();
            chunks_[index.lod][fid][flatten_id].chunk_origin = chunk_origin;
            chunks_[index.lod][fid][flatten_id].skirt_depth = std::max(height_max - height_min, 5.0f);
        }
    }
}

std::shared_ptr<Object> PlanetActor::resolveMesh(const std::string &label) {
    if (label.empty()) {
        return nullptr;
    }
    std::string asset_path = vernon_base_dir + "applications/robot/assets/props/meshes/product/";
    asset_path += terrainMeshFileName(label);
    auto iter = mesh_instances_.find(asset_path);
    if (iter == mesh_instances_.end()) {
        GLTFParser parser(asset_path);
        GLTFSceneAdaptor adaptor(parser.data());
        auto data = adaptor.buildAssetsData();
        for (auto &node : data.nodes) {
            if (node.second != nullptr) {
                mesh_instances_[asset_path] = node.first;
                return mesh_instances_[asset_path];
            }
        }
        return nullptr;
    }
    // exist, create instance
    std::cout << "create instance" << std::endl;
    auto obj = iter->second;
    std::shared_ptr<Object> instance_obj = std::make_shared<Object>();
    auto *mesh_comp = instance_obj->addGeometryComponent<DeformableMeshComponent>();
    obj->geometries().visit([&](auto &&comp) {
        using GeoTy = std::remove_const_t<std::decay_t<decltype(comp)>>;
        if constexpr (std::is_same_v<GeoTy, DeformableMeshComponent *>) {
            mesh_comp->setMesh(comp->getMesh());
            for (const auto &[name, material] : comp->materials()) {
                mesh_comp->setMaterial(material, name);
            }
        }
    });
    return instance_obj;
}

void PlanetActor::spawnMeshes(u32 fid, const utils::QuadNodeIndex &index, const TerrainChunk &chunk) {
    // chunk.meshes is keyed by GLOBAL cell index at the finest grid
    // level (max_lod = leaf_lod + resolution_power), regardless of the
    // chunk's own LOD. That keeps mesh world-position computation
    // identical for leaves and ancestors and makes ancestor-bake's
    // mesh merge a trivial concat (see bakeAncestorChunk).
    const u32 resolution_power = planet_->resolutionPower();
    const u32 leaf_lod = planet_->lodNum() - 1;
    const u32 max_lod = leaf_lod + resolution_power;
    const f64 tiles = static_cast<f64>(1ULL << max_lod);
    // The chunk's heightmap is at its own (chunk-local) resolution. To
    // sample the height under a mesh that lives at global cell `grid`,
    // map the global key back to the chunk's internal grid:
    //   - chunk covers global cells [start_u, start_u + span) per axis,
    //     where start_u = index.u_idx * (1 << (max_lod - index.lod)).
    //   - chunk has R_chunk cells per axis (R_chunk = leaf_res >>
    //     (leaf_lod - index.lod)).
    //   - each internal cell therefore covers `cells_per_internal`
    //     global cells = (1 << (max_lod - index.lod)) / R_chunk.
    const u32 lod_shift = max_lod - index.lod;
    const u32 chunk_start_u_global = index.u_idx << lod_shift;
    const u32 chunk_start_v_global = index.v_idx << lod_shift;
    const u32 r_chunk = static_cast<u32>(chunk.height_map.rows());
    const u32 cells_per_internal = (r_chunk == 0) ? 1U : ((1U << lod_shift) / r_chunk);
    for (const auto &[grid, mesh_data] : chunk.meshes) {
        const u32 internal_u_idx = (grid.first - chunk_start_u_global) / cells_per_internal;
        const u32 internal_v_idx = (grid.second - chunk_start_v_global) / cells_per_internal;
        const f32 height = chunk.height_map(internal_u_idx, internal_v_idx);
        for (const auto &mesh : mesh_data) {
            auto obj = resolveMesh(mesh.label);
            if (obj == nullptr) {
                continue;
            }
            // scene_->addObject(obj);
            std::cout << "height=" << height << std::endl;
            std::cout << "obj origin=" << obj->relativeOrigin().transpose() << std::endl;
            std::cout << "obj rotation=" << obj->relativeAxis() << std::endl;
            obj->geometries().visit([&](auto &&comp) {
                std::cout << "comp name=" << comp->name() << std::endl;
                std::cout << "comp origin=" << comp->relativeOrigin().transpose() << std::endl;
                std::cout << "comp rotation=" << comp->relativeAxis() << std::endl;
            });

            std::cout << "mesh lod=" << max_lod << std::endl;
            const f64 a = ((static_cast<f64>(grid.first) + 0.5) / tiles) * 2.0 - 1.0;
            const f64 b = ((static_cast<f64>(grid.second) + 0.5) / tiles) * 2.0 - 1.0;
            Eigen::Vector3d mesh_dir = planet_->cubeFaceToXYZ<f64>(fid, a, b).normalized();
            // Drop the mesh onto the depth-rebuilt terrain surface at its 2D
            // cell. Placement only supplies the 2D footprint (east/north +
            // label/size/yaw); the vertical position comes from the heightmap
            // sampled above, never a baked-in global height.
            Eigen::Vector3d mesh_ecef = mesh_dir * (planet_->radius() + height);
            Eigen::Vector3f mesh_enu = (enu_basis_.transpose() * (mesh_ecef - anchor_ecef_)).cast<float>();
            Eigen::AngleAxisf rot(M_PI, Eigen::Vector3f(0, 1, 0));
            obj->setRelativeFrame(mesh_enu, rot.toRotationMatrix());
            const auto aabb = obj->getAxisAlignedBound();
            const f32 scale = terrainMeshBaseScale(mesh.label, aabb.size()) * std::max(0.01F, mesh.size_scale);
            obj->setLocalScale(Eigen::Vector3f(scale, scale, scale));
            std::cout << "mesh_enu=" << mesh_enu.transpose() << std::endl;
            std::cout << "final origin=" << obj->relativeOrigin().transpose() << std::endl;
            scene_->addObject(obj);
        }
    }
}

} // namespace vernon
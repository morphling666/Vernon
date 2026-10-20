#ifndef VERNON_SCENE_PLANET_ACTOR_H
#define VERNON_SCENE_PLANET_ACTOR_H

#include "procedual_generator/landscape.h"
#include "render/texture/texture.h"

namespace vernon {
class Scene;

class PlanetActor {
public:
    struct ChunkInfo {
        i32 lod;
        i32 u_idx;
        i32 v_idx;
        f32 height_min;
        f32 height_max;
        f32 skirt_depth;
        Eigen::Vector3f chunk_center_dir;
        Eigen::Vector3f chunk_origin;
        render::Texture2D height_map;
        render::Texture2D water_mask_map;
        render::Texture2D layer_weight_map;
    };
    using ChunkMap = std::unordered_map<u32, std::unordered_map<u32, std::unordered_map<TerrainChunkId, ChunkInfo>>>;
    using ChunkSelection = std::vector<std::pair<u32, utils::QuadNodeIndex>>;

    PlanetActor(Planet *planet, Scene *scene);
    Planet *planet() { return planet_; }
    void update(const GlobalPosition &anchor);
    const ChunkMap &getChunks() const;
    void setChunkSelectionOverride(ChunkSelection chunks);
    void clearChunkSelectionOverride();

private:
    std::shared_ptr<Object> resolveMesh(const std::string &label);
    void spawnMeshes(u32 fid, const utils::QuadNodeIndex &index, const TerrainChunk &chunk);

    Eigen::Matrix3d enu_basis_;
    Eigen::Vector3d anchor_ecef_;
    TerrainCameraParam camera_param_;
    std::unordered_map<std::string, std::shared_ptr<Object>> mesh_instances_;
    ChunkSelection chunk_selection_override_;
    // {lod, {fid, {chunk_id, chunk}}}
    ChunkMap chunks_;
    Planet *planet_;
    Scene *scene_;
};

} // namespace vernon

#endif
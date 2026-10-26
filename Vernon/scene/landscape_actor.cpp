#include "scene/landscape_actor.h"

#include <unordered_set>
#include <utility>
#include <vector>

namespace vernon {
namespace {

std::string landscapeTileName(const utils::QuadNodeIndex &index) {
    return "terrain l" + std::to_string(index.lod) + " u" + std::to_string(index.u_idx) + " v" +
           std::to_string(index.v_idx);
}

} // namespace

Result<render::TerrainPatch, std::string>
landscapeTilePatch(const Landscape &landscape, const utils::QuadNodeIndex &index, const TerrainTile &tile) {
    auto cells = terrainTileCells(landscapeTileName(index), tile);
    if (!cells) {
        return Err(std::move(cells).unwrap_err());
    }
    render::TerrainPatch patch = std::move(cells).unwrap();
    patch.surface = render::TerrainSurface::Plane;
    const f64 tiles = static_cast<f64>(1ULL << index.lod);
    patch.center = terrainCellCenter(index.u_idx, index.v_idx, tiles);
    patch.extent = 2.0 / tiles;
    patch.radius = landscape.length() / 2.0;
    return Ok(std::move(patch));
}

LandscapeActor::LandscapeActor(Landscape *landscape, world::World *world, world::Entity parent,
                               MaterialRef terrain_material)
    : landscape_(landscape), world_(world), root_(spawnTerrainRoot(*world_, "landscape", parent)) {
    terrain_material_ = spawnTerrainMaterial(*world_, root_, std::move(terrain_material));
}

LandscapeActor::~LandscapeActor() {
    if (world_->alive(root_)) {
        world_->destroy(root_).expect("the landscape root is alive");
    }
}

Option<world::Entity> LandscapeActor::tileEntity(const utils::QuadNodeIndex &index) const {
    const auto found = tiles_.find(landscape_->getTileFlattenId(index));
    if (found == tiles_.end()) {
        return none;
    }
    return found->second.entity;
}

Result<Unit, std::string> LandscapeActor::update(const TerrainCamera &camera) {
    std::vector<TerrainTileId> selected;
    landscape_->regionSelection(
        calculateTerrainCameraParam(camera, Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity()), selected);
    std::vector<utils::QuadNodeIndex> visible;
    visible.reserve(selected.size());
    for (const TerrainTileId id : selected) {
        visible.push_back(landscape_->getTileIndex(id));
    }
    landscape_->getLandscape()->bakeAncestors(visible);
    const std::unordered_set<TerrainTileId> keep(selected.begin(), selected.end());
    for (auto iter = tiles_.begin(); iter != tiles_.end();) {
        if (keep.count(iter->first) != 0) {
            ++iter;
            continue;
        }
        world_->destroy(iter->second.entity).expect("the landscape's tiles stay alive");
        iter = tiles_.erase(iter);
    }
    for (const TerrainTileId id : keep) {
        const utils::QuadNodeIndex index = landscape_->getTileIndex(id);
        const TerrainTile &tile = landscape_->loadTile(index);
        const auto [found, inserted] = tiles_.try_emplace(id);
        TileEntry &entry = found->second;
        if (!inserted && entry.version == tile.version) {
            continue;
        }
        auto patch = landscapeTilePatch(*landscape_, index, tile);
        auto drawn = patch ? drawTerrainTile(*world_, root_, terrain_material_, landscapeTileName(index),
                                             std::move(patch).unwrap(), entry.entity)
                           : Result<Eigen::Vector3d, std::string>(Err(std::move(patch).unwrap_err()));
        if (!drawn) {
            if (inserted) {
                tiles_.erase(found);
            }
            return Err(std::move(drawn).unwrap_err());
        }
        entry.version = tile.version;
    }
    return Ok(unit);
}

} // namespace vernon
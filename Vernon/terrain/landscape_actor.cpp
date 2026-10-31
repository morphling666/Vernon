#include "terrain/landscape_actor.h"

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

std::string LandscapeTerrainSource::tileName(u32 /*chart*/, const utils::QuadNodeIndex &index) const {
    return landscapeTileName(index);
}

LandscapeActor::LandscapeActor(Landscape *landscape, world::World *world, world::Entity parent,
                               MaterialRef terrain_material, PropCatalog props)
    : landscape_(landscape), world_(world), root_(spawnTerrainRoot(*world_, "landscape", parent)),
      terrain_material_(spawnTerrainMaterial(*world_, root_, std::move(terrain_material))), source_(*landscape),
      tiles_(source_, *world_, root_, terrain_material_, std::move(props)) {}

LandscapeActor::~LandscapeActor() {
    if (world_->alive(root_)) {
        world_->destroy(root_).expect("the landscape root is alive");
    }
}

Option<world::Entity> LandscapeActor::tileEntity(const utils::QuadNodeIndex &index) const {
    return tiles_.tileEntity({0, landscape_->getTileFlattenId(index)});
}

std::vector<world::Entity> LandscapeActor::siteEntities(const utils::QuadNodeIndex &index) const {
    return tiles_.siteEntities({0, landscape_->getTileFlattenId(index)});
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
    return draw(visible, camera.anchor_from_camera.translation());
}

Result<Unit, std::string> LandscapeActor::update(const std::vector<utils::QuadNodeIndex> &tiles,
                                                 const Eigen::Vector3d &eye) {
    return draw(tiles, eye);
}

Result<Unit, std::string> LandscapeActor::draw(const std::vector<utils::QuadNodeIndex> &visible,
                                               const Eigen::Vector3d &eye) {
    landscape_->getLandscape()->bakeAncestors(visible);
    std::unordered_set<DressedTiles::Key> keep;
    for (const utils::QuadNodeIndex &index : visible) {
        keep.insert({0, landscape_->getTileFlattenId(index)});
    }
    return tiles_.draw(keep, eye);
}

} // namespace vernon

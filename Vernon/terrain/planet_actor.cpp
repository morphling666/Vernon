#include "terrain/planet_actor.h"

#include "terrain/terrain_tiles.h"
#include "world/transform_hierarchy.h"

#include <unordered_set>

namespace vernon {

namespace {

using Rigid = utils::RigidTransform<f64, 3>;

Eigen::Vector3d anchorEcef(const GlobalPosition &anchor, f64 radius) {
    return anchor.gpsToUnit() * (anchor.altitude + radius);
}

std::string tileName(u32 fid, const utils::QuadNodeIndex &index) {
    return "terrain f" + std::to_string(fid) + " l" + std::to_string(index.lod) + " u" + std::to_string(index.u_idx) +
           " v" + std::to_string(index.v_idx);
}

} // namespace

Result<render::TerrainPatch, std::string> terrainTilePatch(const Planet &planet, u32 fid,
                                                           const utils::QuadNodeIndex &index, const TerrainTile &tile) {
    auto cells = terrainTileCells(tileName(fid, index), tile);
    if (!cells) {
        return Err(std::move(cells).unwrap_err());
    }
    render::TerrainPatch patch = std::move(cells).unwrap();
    const Eigen::Vector3d normal = planet.cubeFaceToXYZ<f64>(fid, 0.0, 0.0);
    patch.face.col(0) = planet.cubeFaceToXYZ<f64>(fid, 1.0, 0.0) - normal;
    patch.face.col(1) = planet.cubeFaceToXYZ<f64>(fid, 0.0, 1.0) - normal;
    patch.face.col(2) = normal;
    const f64 tiles = static_cast<f64>(1ULL << index.lod);
    patch.center = terrainCellCenter(index.u_idx, index.v_idx, tiles);
    patch.extent = 2.0 / tiles;
    patch.radius = planet.radius();
    return Ok(std::move(patch));
}

Option<SpawnFieldMetaData> PlanetTerrainSource::loadSpawnField(SpawnFieldId id) const {
    SpawnFieldMetaData field;
    if (!planet_->loadSpawnField(id, field)) {
        return none;
    }
    return field;
}

std::string PlanetTerrainSource::tileName(u32 chart, const utils::QuadNodeIndex &index) const {
    return vernon::tileName(chart, index);
}

PlanetActor::PlanetActor(Planet *planet, world::World *world, world::Entity parent, MaterialRef terrain_material,
                         PropCatalog props)
    : planet_(planet), world_(world), parent_(parent), root_(spawnTerrainRoot(*world_, "planet", parent)),
      terrain_material_(spawnTerrainMaterial(*world_, root_, std::move(terrain_material))), source_(*planet),
      tiles_(source_, *world_, root_, terrain_material_, std::move(props)) {}

PlanetActor::~PlanetActor() {
    if (world_->alive(root_)) {
        world_->destroy(root_).expect("the planet root is alive");
    }
}

Option<world::Entity> PlanetActor::tileEntity(u32 fid, const utils::QuadNodeIndex &index) const {
    return tiles_.tileEntity({fid, planet_->getTileFlattenId(fid, index)});
}

std::vector<world::Entity> PlanetActor::siteEntities(u32 fid, const utils::QuadNodeIndex &index) const {
    return tiles_.siteEntities({fid, planet_->getTileFlattenId(fid, index)});
}

Result<f64, std::string> PlanetActor::groundHeight(f64 east, f64 north) const {
    // A planet has a positive radius, so only an actor that never drew has its anchor at the planet's center.
    if (anchor_ecef_.isZero()) {
        return Err(std::string("the planet has drawn around no anchor yet"));
    }
    // The terrain is sampled along the direction through the point at the height the previous sample found; each
    // sample shrinks the error by the terrain's slope times the distance from the anchor over the radius.
    constexpr i32 samples = 2;
    f64 height = 0.0;
    for (i32 sample = 0; sample < samples; ++sample) {
        const Eigen::Vector3d direction =
            (anchor_ecef_ + (enu_basis_ * Eigen::Vector3d(east, north, height))).normalized();
        const Eigen::Vector3d surface = direction * (planet_->radius() + planet_->sampleHeight(direction));
        height = enu_basis_.col(2).dot(surface - anchor_ecef_);
    }
    return Ok(height);
}

Result<f64, std::string> PlanetActor::surfaceHeight(f64 east, f64 north, f64 below) const {
    auto ground = groundHeight(east, north);
    if (!ground) {
        return ground;
    }
    return Ok(tiles_.surfaceHeight(ground.unwrap(), east, north, below));
}

Result<Unit, std::string> PlanetActor::update(const GlobalPosition &anchor, const TerrainCamera &camera) {
    std::unordered_map<u32, std::vector<TerrainTileId>> selected;
    planet_->regionSelection(
        calculateTerrainCameraParam(camera, anchorEcef(anchor, planet_->radius()), anchor.getENUBasis()), selected);
    return draw(anchor, selected, camera.anchor_from_camera.translation());
}

Result<Unit, std::string> PlanetActor::update(const GlobalPosition &anchor, const TileSelection &tiles) {
    std::unordered_map<u32, std::vector<TerrainTileId>> selected;
    for (const auto &[fid, index] : tiles) {
        selected[fid].push_back(planet_->getTileFlattenId(fid, index));
    }
    return draw(anchor, selected, Eigen::Vector3d::Zero());
}

Result<Unit, std::string> PlanetActor::draw(const GlobalPosition &anchor,
                                            const std::unordered_map<u32, std::vector<TerrainTileId>> &selected,
                                            const Eigen::Vector3d &eye) {
    const Eigen::Matrix3d enu_basis = anchor.getENUBasis();
    const Eigen::Vector3d anchor_ecef = anchorEcef(anchor, planet_->radius());
    if (enu_basis != enu_basis_ || anchor_ecef != anchor_ecef_) {
        auto rotation = utils::Rotation<f64, 3>::from(enu_basis.transpose());
        if (!rotation) {
            return Err(std::string("the planet anchor has no east-north-up basis"));
        }
        auto anchor_from_planet = Rigid::from(std::move(rotation).unwrap(), -(enu_basis.transpose() * anchor_ecef));
        if (!anchor_from_planet) {
            return Err(std::string("the planet anchor is not finite"));
        }
        world_->set(root_, ParentFromLocal{parent_, std::move(anchor_from_planet).unwrap()})
            .expect("the planet root takes a transform");
        enu_basis_ = enu_basis;
        anchor_ecef_ = anchor_ecef;
        tiles_.setFrame(enu_basis_, anchor_ecef_);
    }

    std::unordered_set<TileKey> keep;
    for (const auto &[fid, ids] : selected) {
        std::vector<utils::QuadNodeIndex> visible;
        for (const TerrainTileId id : ids) {
            visible.push_back(planet_->getTileIndex(fid, id));
            keep.insert({fid, id});
        }
        if (auto *landscape = planet_->getLandscape(fid); landscape != nullptr) {
            landscape->bakeAncestors(visible);
        }
    }
    return tiles_.draw(keep, eye);
}

} // namespace vernon

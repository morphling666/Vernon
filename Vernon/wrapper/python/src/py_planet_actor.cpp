#include "py_planet_actor.h"

#include "asset/asset_service.h"

#include <stdexcept>

namespace vernon {

PyPlanetActor::PyPlanetActor(PyPlanet *planet, PyScene *scene) : scene_(scene) {
    auto material = asset::AssetService::load<render::material::MaterialInstance>(asset::AssetId("materials/terrain"));
    if (!material) {
        throw std::runtime_error(material.unwrap_err());
    }
    actor_ = std::make_unique<PlanetActor>(&planet->getPlanet(), &scene->getWorld(), material.unwrap().shared());
}

void PyPlanetActor::update(f64 lat, f64 lon, f64 alt) {
    const GlobalPosition anchor{lat, lon, alt};
    Result<Unit, std::string> updated = Ok(Unit{});
    if (tile_selection_.empty()) {
        auto placed = Camera::cast(scene_->getWorld(), scene_->camera());
        if (!placed) {
            throw std::runtime_error(placed.unwrap_err());
        }
        auto camera = terrainCamera(placed.unwrap(), scene_->extent());
        if (!camera) {
            throw std::runtime_error(camera.unwrap_err());
        }
        updated = actor_->update(anchor, camera.unwrap());
    } else {
        updated = actor_->update(anchor, tile_selection_);
    }
    if (!updated) {
        throw std::runtime_error(updated.unwrap_err());
    }
}

void PyPlanetActor::setTileSelection(const std::vector<std::tuple<u32, u32, u32, u32>> &tiles) {
    tile_selection_.clear();
    for (const auto &[fid, lod, u_idx, v_idx] : tiles) {
        tile_selection_.emplace_back(fid, utils::QuadNodeIndex{lod, u_idx, v_idx});
    }
}

} // namespace vernon

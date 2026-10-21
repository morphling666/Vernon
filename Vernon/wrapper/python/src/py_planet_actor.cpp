#include "py_planet_actor.h"

#include "asset/asset_service.h"

#include <stdexcept>

namespace vernon {

PyPlanetActor::PyPlanetActor(PyPlanet *planet, PyScene *scene) {
    auto material = asset::AssetService::load<render::material::MaterialInstance>(asset::AssetId("materials/terrain"));
    if (!material) {
        throw std::runtime_error(material.unwrap_err());
    }
    actor_ = std::make_unique<PlanetActor>(&planet->getPlanet(), &scene->getScene(), material.unwrap().shared());
}

void PyPlanetActor::update(f64 lat, f64 lon, f64 alt) {
    auto updated = actor_->update(GlobalPosition{lat, lon, alt});
    if (!updated) {
        throw std::runtime_error(updated.unwrap_err());
    }
}

void PyPlanetActor::setTileSelection(const std::vector<std::tuple<u32, u32, u32, u32>> &tiles) {
    PlanetActor::TileSelection selection;
    for (const auto &[fid, lod, u_idx, v_idx] : tiles) {
        selection.emplace_back(fid, utils::QuadNodeIndex{lod, u_idx, v_idx});
    }
    actor_->setTileSelectionOverride(std::move(selection));
}

} // namespace vernon

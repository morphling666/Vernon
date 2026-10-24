#include "py_planet_actor.h"
#include "py_allowed.h"

#include "api/generated/vernon_api_cpp.h"
#include "asset/asset_service.h"

#include <stdexcept>

namespace vernon {

PyPlanetActor::PyPlanetActor(PyPlanet *planet, const api::python::World &world, const api::python::Viewport &viewport,
                             VernonEngineEntity camera)
    : viewport_(viewport.handle().bits), camera_(api::fromC(camera)) {
    auto found = api::worldTable().find(world.handle().bits, "world");
    if (!found) {
        throw std::runtime_error(found.unwrap_err().message);
    }
    world_ = &found.unwrap().get();
    requireAllowed(world::checkStructural(*world_));
    auto material = asset::AssetService::load<render::material::MaterialInstance>(asset::AssetId("materials/terrain"));
    if (!material) {
        throw std::runtime_error(material.unwrap_err());
    }
    actor_ = std::make_unique<PlanetActor>(&planet->getPlanet(), world_, material.unwrap().shared());
}

void PyPlanetActor::update(f64 lat, f64 lon, f64 alt) {
    requireAllowed(world::checkStructural(*world_));
    const GlobalPosition anchor{lat, lon, alt};
    Result<Unit, std::string> updated = Ok(Unit{});
    if (tile_selection_.empty()) {
        auto viewport = api::viewportTable().find(viewport_, "viewport");
        if (!viewport) {
            throw std::runtime_error(viewport.unwrap_err().message);
        }
        auto placed = Camera::cast(*world_, camera_);
        if (!placed) {
            throw std::runtime_error(placed.unwrap_err());
        }
        auto camera = terrainCamera(placed.unwrap(), viewport.unwrap().get().extent());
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

f64 PyPlanetActor::groundHeight(f64 east, f64 north) const {
    auto height = actor_->groundHeight(east, north);
    if (!height) {
        throw std::runtime_error(height.unwrap_err());
    }
    return height.unwrap();
}

void PyPlanetActor::setTileSelection(const std::vector<std::tuple<u32, u32, u32, u32>> &tiles) {
    tile_selection_.clear();
    for (const auto &[fid, lod, u_idx, v_idx] : tiles) {
        tile_selection_.emplace_back(fid, utils::QuadNodeIndex{lod, u_idx, v_idx});
    }
}

} // namespace vernon

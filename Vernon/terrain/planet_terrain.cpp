#include "terrain/planet_terrain.h"

#include "terrain/planet_actor.h"

#include <cmath>
#include <utility>

namespace vernon {
namespace {

Result<Unit, std::string> checkPlanet(const PlanetTerrain &terrain) {
    if (terrain.storage.empty()) {
        return Err(std::string("a planet terrain names no storage folder"));
    }
    if (!std::isfinite(terrain.radius) || terrain.radius <= 0.0) {
        return Err(std::string("a planet terrain's radius is not positive"));
    }
    if (terrain.lod_count == 0) {
        return Err(std::string("a planet terrain has no level of detail"));
    }
    return Ok(Unit{});
}

bool samePlanet(const PlanetTerrain &a, const PlanetTerrain &b) {
    return a.storage == b.storage && a.props == b.props && a.radius == b.radius && a.lod_count == b.lod_count &&
           a.resolution_power == b.resolution_power;
}

class PlanetTerrainBackend final : public TerrainBackend {
public:
    PlanetTerrainBackend(world::World &world, world::Entity entity, MaterialRef material)
        : world_(&world), entity_(entity), material_(std::move(material)) {}

    /// Builds the planet anew unless the component's planet is the one drawn, and keeps its anchor.
    Result<Unit, std::string> refresh() {
        auto read = world_->get<PlanetTerrain>(entity_);
        if (!read) {
            return Err("entity " + world::describe(entity_) + " has no planet terrain");
        }
        const PlanetTerrain wanted = read->get();
        if (planet_ == nullptr || !samePlanet(wanted, fields_)) {
            if (auto checked = checkPlanet(wanted); !checked) {
                return Err(std::move(checked).unwrap_err());
            }
            auto props = loadProps(wanted.props);
            if (!props) {
                return Err(std::move(props).unwrap_err());
            }
            // The old actor's tiles read the old planet, so they go before it.
            actor_.reset();
            planet_ =
                std::make_unique<Planet>(wanted.radius, wanted.lod_count, wanted.resolution_power, wanted.storage);
            actor_ =
                std::make_unique<PlanetActor>(planet_.get(), world_, entity_, material_, std::move(props).unwrap());
        }
        fields_ = wanted;
        return Ok(unit);
    }

    Result<Unit, std::string> update(const TerrainCamera &camera) override {
        if (auto refreshed = refresh(); !refreshed) {
            return refreshed;
        }
        return actor_->update(GlobalPosition{fields_.latitude, fields_.longitude, fields_.altitude}, camera);
    }

    Result<f64, std::string> groundHeight(f64 east, f64 north) const override {
        return actor_->groundHeight(east, north);
    }
    Result<f64, std::string> surfaceHeight(f64 east, f64 north, f64 below) const override {
        return actor_->surfaceHeight(east, north, below);
    }

    world::Entity root() const override { return actor_->root(); }

    usize tileCount() const override { return actor_->tileCount(); }

private:
    world::World *world_;
    world::Entity entity_;
    MaterialRef material_;
    // The fields `planet_` was built from, with the anchor last read.
    PlanetTerrain fields_;
    // The actor reads the planet, so it is declared after it to be destroyed first.
    std::unique_ptr<Planet> planet_;
    std::unique_ptr<PlanetActor> actor_;
};

} // namespace

Result<std::unique_ptr<TerrainBackend>, std::string>
createPlanetTerrainBackend(world::World &world, world::Entity entity, MaterialRef material) {
    auto backend = std::make_unique<PlanetTerrainBackend>(world, entity, std::move(material));
    if (auto built = backend->refresh(); !built) {
        return Err(std::move(built).unwrap_err());
    }
    return Ok(std::unique_ptr<TerrainBackend>(std::move(backend)));
}

} // namespace vernon

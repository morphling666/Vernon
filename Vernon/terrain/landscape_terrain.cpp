#include "terrain/landscape_terrain.h"

#include "terrain/landscape_actor.h"

#include <cmath>
#include <utility>

namespace vernon {
namespace {

Result<Unit, std::string> checkLandscape(const LandscapeTerrain &terrain) {
    if (terrain.storage.empty()) {
        return Err(std::string("a landscape names no storage folder"));
    }
    if (!std::isfinite(terrain.length) || terrain.length <= 0.0) {
        return Err(std::string("a landscape's length is not positive"));
    }
    if (terrain.lod_count == 0) {
        return Err(std::string("a landscape has no level of detail"));
    }
    return Ok(Unit{});
}

bool sameLandscape(const LandscapeTerrain &a, const LandscapeTerrain &b) {
    return a.storage == b.storage && a.props == b.props && a.length == b.length && a.lod_count == b.lod_count &&
           a.resolution_power == b.resolution_power;
}

class LandscapeTerrainBackend final : public TerrainBackend {
public:
    LandscapeTerrainBackend(world::World &world, world::Entity entity, MaterialRef material)
        : world_(&world), entity_(entity), material_(std::move(material)) {}

    /// Builds the landscape anew unless the component's is the one drawn.
    Result<Unit, std::string> refresh() {
        auto read = world_->get<LandscapeTerrain>(entity_);
        if (!read) {
            return Err("entity " + world::describe(entity_) + " has no landscape");
        }
        const LandscapeTerrain wanted = read->get();
        if (landscape_ != nullptr && sameLandscape(wanted, fields_)) {
            return Ok(unit);
        }
        if (auto checked = checkLandscape(wanted); !checked) {
            return Err(std::move(checked).unwrap_err());
        }
        auto props = loadProps(wanted.props);
        if (!props) {
            return Err(std::move(props).unwrap_err());
        }
        // The old actor's tiles read the old landscape, so they go before it.
        actor_.reset();
        landscape_ =
            std::make_unique<Landscape>(wanted.length, wanted.lod_count, wanted.resolution_power, wanted.storage);
        actor_ =
            std::make_unique<LandscapeActor>(landscape_.get(), world_, entity_, material_, std::move(props).unwrap());
        fields_ = wanted;
        return Ok(unit);
    }

    Result<Unit, std::string> update(const TerrainCamera &camera) override {
        if (auto refreshed = refresh(); !refreshed) {
            return refreshed;
        }
        return actor_->update(camera);
    }

    Result<f64, std::string> groundHeight(f64 east, f64 north) const override {
        return Ok(actor_->groundHeight(east, north));
    }
    Result<f64, std::string> surfaceHeight(f64 east, f64 north, f64 below) const override {
        return Ok(actor_->surfaceHeight(east, north, below));
    }

    world::Entity root() const override { return actor_->root(); }

    usize tileCount() const override { return actor_->tileCount(); }

private:
    world::World *world_;
    world::Entity entity_;
    MaterialRef material_;
    // The fields `landscape_` was built from.
    LandscapeTerrain fields_;
    // The actor reads the landscape, so it is declared after it to be destroyed first.
    std::unique_ptr<Landscape> landscape_;
    std::unique_ptr<LandscapeActor> actor_;
};

} // namespace

Result<std::unique_ptr<TerrainBackend>, std::string>
createLandscapeTerrainBackend(world::World &world, world::Entity entity, MaterialRef material) {
    auto backend = std::make_unique<LandscapeTerrainBackend>(world, entity, std::move(material));
    if (auto built = backend->refresh(); !built) {
        return Err(std::move(built).unwrap_err());
    }
    return Ok(std::unique_ptr<TerrainBackend>(std::move(backend)));
}

} // namespace vernon

#include "api/c_values.h"
#include "api/generated/vernon_engine_api_impl.h"

namespace vernon::api::impl {

vh::Result<std::unique_ptr<Terrain>> terrain_create(world::World &world, world::Entity entity) {
    return toVh(Terrain::create(world, entity));
}

vh::Status terrain_destroy(std::unique_ptr<Terrain> /*terrain*/) { return {}; }

vh::Status terrain_update(Terrain &terrain, world::Entity camera, const VernonEngineExtent &extent) {
    return toVh(terrain.update(camera, {extent.width, extent.height}));
}

vh::Result<f64> terrain_ground_height(const Terrain &terrain, f64 east, f64 north) {
    return toVh(terrain.groundHeight(east, north));
}

vh::Result<f64> terrain_surface_height(const Terrain &terrain, f64 east, f64 north, f64 below) {
    return toVh(terrain.surfaceHeight(east, north, below));
}

} // namespace vernon::api::impl

#include "api/generated/vernon_api_cpp.h"

namespace vernon::api::impl {

Result<std::unique_ptr<Terrain>, std::string> terrainCreate(world::World &world, world::Entity entity) {
    return Terrain::create(world, entity);
}

Result<Unit, std::string> terrainUpdate(Terrain &terrain, world::Entity camera, const VernonEngineExtent &extent) {
    return terrain.update(camera, {extent.width, extent.height});
}

Result<f64, std::string> terrainGroundHeight(Terrain &terrain, f64 east, f64 north) {
    return terrain.groundHeight(east, north);
}

Result<f64, std::string> terrainSurfaceHeight(Terrain &terrain, f64 east, f64 north, f64 below) {
    return terrain.surfaceHeight(east, north, below);
}

} // namespace vernon::api::impl
#ifndef VERNON_PYTHON_PLANET_ACTOR_H
#define VERNON_PYTHON_PLANET_ACTOR_H

#include "api/generated/vernon_api_python.h"
#include "py_landscape.h"
#include "scene/planet_actor.h"

#include <memory>
#include <tuple>
#include <vector>

namespace vernon {

/// A `PlanetActor` drawing a Python planet into a world with the builtin terrain material, selecting tiles for a
/// camera entity of the world at the extent of a viewport. The planet and the world must outlive it.
class PyPlanetActor {
public:
    PyPlanetActor(PyPlanet *planet, const api::python::World &world, const api::python::Viewport &viewport,
                  VernonEngineEntity camera);

    void update(f64 lat, f64 lon, f64 alt);
    /// (fid, lod, u_idx, v_idx) of the tiles to draw instead of those selected for the camera; none selects
    /// for the camera again.
    void setTileSelection(const std::vector<std::tuple<u32, u32, u32, u32>> &tiles);
    usize tileCount() const { return actor_->tileCount(); }
    /// `PlanetActor::groundHeight`.
    f64 groundHeight(f64 east, f64 north) const;

private:
    world::World *world_;
    u64 viewport_;
    world::Entity camera_;
    PlanetActor::TileSelection tile_selection_;
    std::unique_ptr<PlanetActor> actor_;
};

} // namespace vernon

#endif

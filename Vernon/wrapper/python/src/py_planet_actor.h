#ifndef VERNON_PYTHON_PLANET_ACTOR_H
#define VERNON_PYTHON_PLANET_ACTOR_H

#include "py_landscape.h"
#include "py_scene.h"
#include "scene/planet_actor.h"

#include <memory>
#include <tuple>
#include <vector>

namespace vernon {

/// A `PlanetActor` drawing a Python planet into a Python scene's world with the builtin terrain material, selecting
/// tiles for the scene's camera.
class PyPlanetActor {
public:
    PyPlanetActor(PyPlanet *planet, PyScene *scene);

    void update(f64 lat, f64 lon, f64 alt);
    /// (fid, lod, u_idx, v_idx) of the tiles to draw instead of those selected for the camera; none selects
    /// for the camera again.
    void setTileSelection(const std::vector<std::tuple<u32, u32, u32, u32>> &tiles);
    usize tileCount() const { return actor_->tileCount(); }

private:
    PyScene *scene_;
    PlanetActor::TileSelection tile_selection_;
    std::unique_ptr<PlanetActor> actor_;
};

} // namespace vernon

#endif

#ifndef VERNON_PYTHON_PLANAR_H
#define VERNON_PYTHON_PLANAR_H

#include <nanobind/nanobind.h>

namespace vernon {

/// \brief planar_area.h and road_areas.h, as `libvcore.planar`
void bindPlanar(nanobind::module_ m);

} // namespace vernon

#endif // VERNON_PYTHON_PLANAR_H

#ifndef VERNON_PYTHON_PLACEMENT_INDEX_H
#define VERNON_PYTHON_PLACEMENT_INDEX_H

#include <nanobind/nanobind.h>

namespace vernon {

/// \brief region_index.h and footprint_index.h, as `libvcore.placement_index`
void bindPlacementIndex(nanobind::module_ m);

} // namespace vernon

#endif // VERNON_PYTHON_PLACEMENT_INDEX_H

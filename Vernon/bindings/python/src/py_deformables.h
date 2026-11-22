#ifndef VERNON_PYTHON_DEFORMABLES_H
#define VERNON_PYTHON_DEFORMABLES_H

#include <nanobind/nanobind.h>

namespace vernon {

/// \brief The deformable cook: simulation_generators.h, tetrahedralize.h and deformable_derivation.h, as
/// `libvcore.deformables`
void bindDeformables(nanobind::module_ m);

} // namespace vernon

#endif // VERNON_PYTHON_DEFORMABLES_H

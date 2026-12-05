#ifndef VERNON_PYTHON_PHYSICS_H
#define VERNON_PYTHON_PHYSICS_H

#include <nanobind/nanobind.h>

namespace vernon {

/// \brief The physics worlds of a scene batch held on the device for training (specs/physics/world.md 8), as
/// `libvcore.physics`
void bindPhysics(nanobind::module_ m);

} // namespace vernon

#endif // VERNON_PYTHON_PHYSICS_H

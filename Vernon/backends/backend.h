#ifndef VERNON_BACKENDS_BACKEND_H
#define VERNON_BACKENDS_BACKEND_H

#include "utils/types.h"

namespace vernon::backend {

enum class DeviceBackend : u8 { DirectX, Vulkan, Cuda, Metal, OpenGL, OpenGLES, Cpu };

} // namespace vernon::backend

#endif

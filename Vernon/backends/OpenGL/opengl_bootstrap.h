#ifndef VERNON_BACKENDS_OPENGL_BOOTSTRAP_H
#define VERNON_BACKENDS_OPENGL_BOOTSTRAP_H

#include "backends/OpenGL/opengl_impl.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <VernonRHI.h>

#include <string>

namespace vernon::backend::opengl {

Option<OpenGLVersionInfo> queryVersionInfo();

struct OpenGLDeviceCreateInfo {
    void *window{};
    void *gl_context{};
    void (*make_current)(void *user_data){};
    void *(*get_proc_address)(void *user_data, const char *name){};
    void *callback_user_data{};
};

Result<VernonRhiDevice, std::string> createRhiDevice(const OpenGLDeviceCreateInfo &info);

} // namespace vernon::backend::opengl

#endif

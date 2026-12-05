#ifndef VERNON_BACKENDS_OPENGL_BOOTSTRAP_H
#define VERNON_BACKENDS_OPENGL_BOOTSTRAP_H

#include "backends/OpenGL/opengl_impl.h"

#include <VernonOpenGLContext.h>

namespace vernon::backend::opengl {

struct OpenGLContextHooks {
    void (*make_current)(void *user_data){};
    void *(*get_proc_address)(void *user_data, const char *name){};
    void *user_data{};
};

/// The callbacks a HAL OpenGL device drives the current context through, with that context's version.
VernonOpenGLContextCallbacks openGLContextCallbacks(const OpenGLContextHooks &hooks);

} // namespace vernon::backend::opengl

#endif

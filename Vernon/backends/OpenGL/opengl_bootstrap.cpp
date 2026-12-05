#include "opengl_bootstrap.h"

namespace vernon::backend::opengl {

VernonOpenGLContextCallbacks openGLContextCallbacks(const OpenGLContextHooks &hooks) {
    VernonOpenGLContextCallbacks callbacks{};
    callbacks.struct_size = sizeof(callbacks);
    callbacks.user_data = hooks.user_data;
    callbacks.make_current = hooks.make_current;
    callbacks.get_proc_address = hooks.get_proc_address;
    GLint major = 0;
    GLint minor = 0;
    glGetIntegerv(GL_MAJOR_VERSION, &major);
    glGetIntegerv(GL_MINOR_VERSION, &minor);
    callbacks.api_version_major = static_cast<uint16_t>(major);
    callbacks.api_version_minor = static_cast<uint16_t>(minor);
    return callbacks;
}

} // namespace vernon::backend::opengl

#include "opengl_bootstrap.h"

#include "backends/OpenGL/opengl_impl.h"

namespace vernon::backend::opengl {

Result<VernonRhiDevice, std::string> createRhiDevice(const OpenGLDeviceCreateInfo &info) {
    VernonOpenGLContextCallbacks callbacks{};
    callbacks.struct_size = sizeof(callbacks);
    callbacks.user_data = info.callback_user_data;
    callbacks.make_current = info.make_current;
    callbacks.get_proc_address = info.get_proc_address;
    GLint major = 0;
    GLint minor = 0;
    glGetIntegerv(GL_MAJOR_VERSION, &major);
    glGetIntegerv(GL_MINOR_VERSION, &minor);
    callbacks.api_version_major = static_cast<uint16_t>(major);
    callbacks.api_version_minor = static_cast<uint16_t>(minor);
    const VernonRhiDevice device = vernonRhiCreateOpenGLDevice(&callbacks, 0, info.flags);
    if (device.index == VERNON_RHI_INVALID_HANDLE_INDEX) {
        return Err("Failed to initialize the Engine OpenGL RHI device");
    }
    (void)info.window;
    (void)info.gl_context;
    return Ok(device);
}

} // namespace vernon::backend::opengl

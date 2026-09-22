#include "opengl_bootstrap.h"

#include "backends/OpenGL/opengl_impl.h"

#include <unordered_map>

namespace vernon::backend::opengl {

Option<OpenGLVersionInfo> queryVersionInfo() {
    std::unordered_map<u32, u32> glsl_version_map = {
        {200, 110}, {210, 120}, {300, 130}, {310, 140}, {320, 150} // From 330 gl version is equal to glsl version
    };
    GLint major = 0;
    GLint minor = 0;
    glGetIntegerv(GL_MAJOR_VERSION, &major);
    glGetIntegerv(GL_MINOR_VERSION, &minor);

    u32 gl_version = static_cast<u32>((major * 100) + (minor * 10));
    u32 glsl_version = gl_version;
    if (glsl_version_map.count(gl_version)) {
        glsl_version = glsl_version_map[gl_version];
    } else if (gl_version < 330) {
        return none;
    }
    return OpenGLVersionInfo{gl_version, glsl_version, static_cast<u32>(major), static_cast<u32>(minor)};
}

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
    const VernonRhiDevice device = vernonRhiCreateOpenGLDevice(&callbacks, 0);
    if (device.index == VERNON_RHI_INVALID_HANDLE_INDEX) {
        return Err("Failed to initialize the Engine OpenGL RHI device");
    }
    (void)info.window;
    (void)info.gl_context;
    return Ok(device);
}

} // namespace vernon::backend::opengl

#ifndef VERNON_OPENGL_IMPL_H
#define VERNON_OPENGL_IMPL_H

#if defined(IMGUI_IMPL_OPENGL_ES3)
#include "glad/gles2.h"
// FIXME: only hack for compile
#define GL_TEXTURE_1D GL_TEXTURE_2D
#define GL_BGR GL_RGB
#define GL_BGRA GL_RGBA
#else
#include "glad/gl.h"
#endif

#include "utils/types.h"

#ifdef __EMSCRIPTEN__
#include "examples/libs/emscripten/emscripten_mainloop_stub.h"
#endif

namespace vernon {

struct OpenGLVersionInfo {
    u32 gl_version;
    u32 glsl_version;
    u32 major;
    u32 minor;
};

} // namespace vernon

#endif
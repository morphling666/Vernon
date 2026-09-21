#include "graphics_runtime.h"

#include "backends/OpenGL/opengl_graphics_device.h"

#include <SDL3/SDL.h>
#include <cassert>

namespace vernon::render {
void GraphicsRuntime::makeProgramContextCurrent(void *user_data) {
    auto *runtime = static_cast<program::ProgramRuntimeState *>(user_data);
    SDL_GL_MakeCurrent(static_cast<SDL_Window *>(runtime->window()),
                       reinterpret_cast<SDL_GLContext>(runtime->graphicsContext()));
}

void *GraphicsRuntime::programOpenGLProcAddress(void *, const char *name) {
    return reinterpret_cast<void *>(SDL_GL_GetProcAddress(name));
}

GraphicsRuntime &GraphicsRuntime::instance() {
    static GraphicsRuntime runtime;
    return runtime;
}

Result<Unit, std::string> GraphicsRuntime::initialize(GraphicsBackend backend) {
    GraphicsRuntime &runtime = instance();
    if (initialized()) {
        return Err("GraphicsRuntime is already initialized");
    }
    if (backend != GraphicsBackend::OpenGL) {
        return Err("Unsupported graphics backend");
    }
    runtime.graphics_thread_ = std::this_thread::get_id();
    runtime.program_window_ = SDL_GL_GetCurrentWindow();
    runtime.program_gl_context_ = SDL_GL_GetCurrentContext();
    if (runtime.program_window_ == nullptr || runtime.program_gl_context_ == nullptr) {
        runtime.graphics_thread_ = {};
        return Err("Program runtime requires a current SDL OpenGL context");
    }
    GLint major = 0;
    GLint minor = 0;
    glGetIntegerv(GL_MAJOR_VERSION, &major);
    glGetIntegerv(GL_MINOR_VERSION, &minor);
    VernonOpenGLContextCallbacks callbacks{};
    callbacks.struct_size = sizeof(callbacks);
    auto program_state = std::make_shared<program::ProgramRuntimeState>(
        nullptr, VERNON_RUNTIME_OPENGL, runtime.program_window_, runtime.program_gl_context_);
    callbacks.user_data = program_state.get();
    callbacks.make_current = &GraphicsRuntime::makeProgramContextCurrent;
    callbacks.get_proc_address = &GraphicsRuntime::programOpenGLProcAddress;
    callbacks.api_version_major = static_cast<uint16_t>(major);
    callbacks.api_version_minor = static_cast<uint16_t>(minor);
    const VernonRhiDevice rhi_device = vernonRhiCreateOpenGLDevice(&callbacks, 0);
    if (rhi_device.index == VERNON_RHI_INVALID_HANDLE_INDEX) {
        runtime.graphics_thread_ = {};
        runtime.program_window_ = nullptr;
        runtime.program_gl_context_ = nullptr;
        return Err("Failed to initialize the Engine OpenGL RHI device");
    }
    runtime.device_ = std::make_unique<OpenGLGraphicsDevice>(rhi_device);
    runtime.resident_textures_ = std::make_unique<ResidentTextureStorage>(*runtime.device_);
    runtime.virtual_textures_ = std::make_unique<VirtualTextureStorage>(*runtime.device_);
    VernonRuntimeContext *program_runtime =
        vernonRuntimeCreateForRhiDevice(VERNON_RUNTIME_OPENGL, runtime.device_->rhiDevice());
    if (program_runtime == nullptr) {
        runtime.virtual_textures_.reset();
        runtime.resident_textures_.reset();
        runtime.device_.reset();
        runtime.graphics_thread_ = {};
        runtime.program_window_ = nullptr;
        runtime.program_gl_context_ = nullptr;
        return Err("Failed to initialize external OpenGL Program runtime");
    }
    program_state->setContext(program_runtime);
    runtime.program_runtime_ = std::move(program_state);
    return Ok(unit);
}

void GraphicsRuntime::assertGraphicsThread() const {
#ifndef NDEBUG
    assert(device_ == nullptr || graphics_thread_ == std::this_thread::get_id());
#endif
}

void GraphicsRuntime::flush() {
    GraphicsRuntime &runtime = instance();
    runtime.assertGraphicsThread();
    if (!initialized()) {
        return;
    }
    runtime.virtual_textures_->flush();
    runtime.resident_textures_->flush();
}

void GraphicsRuntime::shutdown() {
    GraphicsRuntime &runtime = instance();
    if (!initialized()) {
        return;
    }
    runtime.assertGraphicsThread();
    runtime.virtual_textures_->clear();
    runtime.resident_textures_->clear();
    flush();
    runtime.virtual_textures_.reset();
    runtime.resident_textures_.reset();
    runtime.program_runtime_.reset();
    runtime.program_window_ = nullptr;
    runtime.program_gl_context_ = nullptr;
    runtime.device_.reset();
    runtime.graphics_thread_ = {};
}

bool GraphicsRuntime::initialized() { return instance().device_ != nullptr; }

GraphicsDevice &GraphicsRuntime::device() {
    GraphicsRuntime &runtime = instance();
    assert(initialized());
    runtime.assertGraphicsThread();
    return *runtime.device_;
}

VernonRhiDevice GraphicsRuntime::rhiDevice() { return device().rhiDevice(); }

ResidentTextureStorage &GraphicsRuntime::residentTextures() {
    GraphicsRuntime &runtime = instance();
    assert(initialized());
    runtime.assertGraphicsThread();
    return *runtime.resident_textures_;
}

VirtualTextureStorage &GraphicsRuntime::virtualTextures() {
    GraphicsRuntime &runtime = instance();
    assert(initialized());
    runtime.assertGraphicsThread();
    return *runtime.virtual_textures_;
}

VernonRuntimeContext &GraphicsRuntime::programRuntime() {
    GraphicsRuntime &runtime = instance();
    assert(initialized() && runtime.program_runtime_ != nullptr);
    runtime.assertGraphicsThread();
    return *runtime.program_runtime_->context();
}

program::SharedProgramRuntime GraphicsRuntime::programRuntimeState() {
    GraphicsRuntime &runtime = instance();
    assert(initialized() && runtime.program_runtime_ != nullptr);
    runtime.assertGraphicsThread();
    return runtime.program_runtime_;
}

} // namespace vernon::render

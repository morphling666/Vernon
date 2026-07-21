#include "graphics_runtime.h"

#include "backends/OpenGL/opengl_graphics_device.h"

#include <SDL3/SDL.h>
#include <cassert>

namespace vernon::render {
PipelineRuntimeState::PipelineRuntimeState(VernonRuntimeContext *context, VernonRuntimeBackend backend, void *window,
                                           void *graphics_context)
    : context_(context), backend_(backend), window_(window), graphics_context_(graphics_context) {}

PipelineRuntimeState::~PipelineRuntimeState() {
    if (context_ != nullptr) {
        const VernonStatus status = vernonRuntimeDestroy(context_);
        assert(status == VERNON_STATUS_OK);
        (void)status;
    }
}

void GraphicsRuntime::makePipelineContextCurrent(void *user_data) {
    auto *runtime = static_cast<PipelineRuntimeState *>(user_data);
    SDL_GL_MakeCurrent(static_cast<SDL_Window *>(runtime->window()),
                       reinterpret_cast<SDL_GLContext>(runtime->graphicsContext()));
}

void *GraphicsRuntime::pipelineOpenGLProcAddress(void *, const char *name) {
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
    runtime.device_ = std::make_unique<OpenGLGraphicsDevice>();
    runtime.resident_textures_ = std::make_unique<ResidentTextureStorage>(*runtime.device_);
    runtime.virtual_textures_ = std::make_unique<VirtualTextureStorage>(*runtime.device_);
    runtime.pipeline_window_ = SDL_GL_GetCurrentWindow();
    runtime.pipeline_gl_context_ = SDL_GL_GetCurrentContext();
    if (runtime.pipeline_window_ == nullptr || runtime.pipeline_gl_context_ == nullptr) {
        runtime.virtual_textures_.reset();
        runtime.resident_textures_.reset();
        runtime.device_.reset();
        runtime.graphics_thread_ = {};
        return Err("Pipeline runtime requires a current SDL OpenGL context");
    }
    GLint major = 0;
    GLint minor = 0;
    glGetIntegerv(GL_MAJOR_VERSION, &major);
    glGetIntegerv(GL_MINOR_VERSION, &minor);
    VernonExternalOpenGLContext external{};
    external.struct_size = sizeof(external);
    auto pipeline_state = std::make_shared<PipelineRuntimeState>(
        nullptr, VERNON_RUNTIME_OPENGL, runtime.pipeline_window_, runtime.pipeline_gl_context_);
    external.user_data = pipeline_state.get();
    external.make_current = &GraphicsRuntime::makePipelineContextCurrent;
    external.get_proc_address = &GraphicsRuntime::pipelineOpenGLProcAddress;
    external.api_version_major = static_cast<uint16_t>(major);
    external.api_version_minor = static_cast<uint16_t>(minor);
    VernonRuntimeContext *pipeline_runtime = vernonRuntimeCreateExternalOpenGL(&external);
    if (pipeline_runtime == nullptr) {
        runtime.virtual_textures_.reset();
        runtime.resident_textures_.reset();
        runtime.device_.reset();
        runtime.graphics_thread_ = {};
        runtime.pipeline_window_ = nullptr;
        runtime.pipeline_gl_context_ = nullptr;
        return Err("Failed to initialize external OpenGL pipeline runtime");
    }
    pipeline_state->setContext(pipeline_runtime);
    runtime.pipeline_runtime_ = std::move(pipeline_state);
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
    runtime.pipeline_runtime_.reset();
    runtime.pipeline_window_ = nullptr;
    runtime.pipeline_gl_context_ = nullptr;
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

VernonRuntimeContext &GraphicsRuntime::pipelineRuntime() {
    GraphicsRuntime &runtime = instance();
    assert(initialized() && runtime.pipeline_runtime_ != nullptr);
    runtime.assertGraphicsThread();
    return *runtime.pipeline_runtime_->context();
}

std::shared_ptr<PipelineRuntimeState> GraphicsRuntime::pipelineRuntimeState() {
    GraphicsRuntime &runtime = instance();
    assert(initialized() && runtime.pipeline_runtime_ != nullptr);
    runtime.assertGraphicsThread();
    return runtime.pipeline_runtime_;
}

} // namespace vernon::render

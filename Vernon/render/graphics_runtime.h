#ifndef VERNON_GRAPHICS_RUNTIME_H
#define VERNON_GRAPHICS_RUNTIME_H

#include "render/backend/graphics_device.h"

#include <memory>
#include <thread>

#include <VernonRuntime.h>

namespace vernon::render {

class PipelineRuntimeState {
public:
    PipelineRuntimeState(VernonRuntimeContext *context, VernonRuntimeBackend backend, void *window = nullptr,
                         void *graphics_context = nullptr);
    PipelineRuntimeState(const PipelineRuntimeState &) = delete;
    PipelineRuntimeState &operator=(const PipelineRuntimeState &) = delete;
    ~PipelineRuntimeState();

    VernonRuntimeContext *context() const { return context_; }
    VernonRuntimeBackend backend() const { return backend_; }
    void *window() const { return window_; }
    void *graphicsContext() const { return graphics_context_; }
    void setContext(VernonRuntimeContext *context) { context_ = context; }

private:
    VernonRuntimeContext *context_{};
    VernonRuntimeBackend backend_{};
    void *window_{};
    void *graphics_context_{};
};

class GraphicsRuntime {
public:
    static Result<Unit, std::string> initialize(GraphicsBackend backend);
    static void flush();
    static void shutdown();

    static bool initialized();
    static GraphicsDevice &device();
    static ResidentTextureStorage &residentTextures();
    static VirtualTextureStorage &virtualTextures();
    static VernonRuntimeContext &pipelineRuntime();
    static std::shared_ptr<PipelineRuntimeState> pipelineRuntimeState();

private:
    GraphicsRuntime() = default;
    static GraphicsRuntime &instance();
    void assertGraphicsThread() const;
    static void makePipelineContextCurrent(void *user_data);
    static void *pipelineOpenGLProcAddress(void *user_data, const char *name);

    std::thread::id graphics_thread_;
    std::unique_ptr<GraphicsDevice> device_;
    std::unique_ptr<ResidentTextureStorage> resident_textures_;
    std::unique_ptr<VirtualTextureStorage> virtual_textures_;
    std::shared_ptr<PipelineRuntimeState> pipeline_runtime_;
    void *pipeline_window_{nullptr};
    void *pipeline_gl_context_{nullptr};
};

} // namespace vernon::render

#endif

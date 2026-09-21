#ifndef VERNON_GRAPHICS_RUNTIME_H
#define VERNON_GRAPHICS_RUNTIME_H

#include "program/program_runtime.h"
#include "render/backend/graphics_device.h"

#include <memory>
#include <thread>

namespace vernon::render {

class GraphicsRuntime {
public:
    static Result<Unit, std::string> initialize(GraphicsBackend backend);
    static void flush();
    static void shutdown();

    static bool initialized();
    static GraphicsDevice &device();
    static VernonRhiDevice rhiDevice();
    static ResidentTextureStorage &residentTextures();
    static VirtualTextureStorage &virtualTextures();
    static VernonRuntimeContext &programRuntime();
    static program::SharedProgramRuntime programRuntimeState();

private:
    GraphicsRuntime() = default;
    static GraphicsRuntime &instance();
    void assertGraphicsThread() const;
    static void makeProgramContextCurrent(void *user_data);
    static void *programOpenGLProcAddress(void *user_data, const char *name);

    std::thread::id graphics_thread_;
    std::unique_ptr<GraphicsDevice> device_;
    std::unique_ptr<ResidentTextureStorage> resident_textures_;
    std::unique_ptr<VirtualTextureStorage> virtual_textures_;
    program::SharedProgramRuntime program_runtime_;
    void *program_window_{nullptr};
    void *program_gl_context_{nullptr};
};

} // namespace vernon::render

#endif

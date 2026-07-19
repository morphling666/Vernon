#ifndef VERNON_GRAPHICS_RUNTIME_H
#define VERNON_GRAPHICS_RUNTIME_H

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
    static ResidentTextureStorage &residentTextures();
    static VirtualTextureStorage &virtualTextures();

private:
    GraphicsRuntime() = default;
    static GraphicsRuntime &instance();
    void assertGraphicsThread() const;

    std::thread::id graphics_thread_;
    std::unique_ptr<GraphicsDevice> device_;
    std::unique_ptr<ResidentTextureStorage> resident_textures_;
    std::unique_ptr<VirtualTextureStorage> virtual_textures_;
};

} // namespace vernon::render

#endif

#include "graphics_runtime.h"

#include "backends/OpenGL/opengl_graphics_device.h"

#include <cassert>

namespace vernon::render {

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

} // namespace vernon::render

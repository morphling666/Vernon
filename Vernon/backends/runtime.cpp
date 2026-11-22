#include "backends/runtime.h"

#include "backends/OpenGL/opengl_bootstrap.h"
#include "backends/OpenGL/opengl_impl.h"
#include "backends/hal_error.h"
#include "utils/format.hpp"

#include <SDL3/SDL.h>
#include <array>
#include <cassert>
#include <mutex>

namespace vernon::backend {
namespace {

#if defined(VERNON_COOKS_OPENGL_PROGRAMS)
constexpr bool cooks_opengl = true;
#else
constexpr bool cooks_opengl = false;
#endif
#if defined(VERNON_COOKS_VULKAN_PROGRAMS)
constexpr bool cooks_vulkan = true;
#else
constexpr bool cooks_vulkan = false;
#endif
#if defined(VERNON_COOKS_DIRECTX_PROGRAMS)
constexpr bool cooks_directx = true;
#else
constexpr bool cooks_directx = false;
#endif
#if defined(VERNON_COOKS_METAL_PROGRAMS)
constexpr bool cooks_metal = true;
#else
constexpr bool cooks_metal = false;
#endif

std::mutex &hookMutex() {
    static std::mutex mutex;
    return mutex;
}

// Durable registries so hooks survive Runtime shutdown + re-initialize (tests).
std::vector<Runtime::Hook> &preShutdownHooks() {
    static std::vector<Runtime::Hook> hooks;
    return hooks;
}

std::vector<Runtime::Hook> &frameEndHooks() {
    static std::vector<Runtime::Hook> hooks;
    return hooks;
}

std::vector<Runtime::Hook> copyHooks(const std::vector<Runtime::Hook> &source) {
    const std::lock_guard<std::mutex> lock(hookMutex());
    return source;
}

DevicePreference &preferredDevice() {
    static DevicePreference preference;
    return preference;
}

u32 deviceFlags(const DevicePreference &preference) {
    return (preference.validation ? VERNON_HAL_DEVICE_VALIDATION : 0U) |
           (preference.labels ? VERNON_HAL_DEVICE_LABELS : 0U);
}

Result<VernonHalDevice *, std::string> createDevice(const VernonHalDeviceDescriptor &descriptor, const char *what) {
    VernonHalDevice *device = nullptr;
    if (vernonHalCreateDevice(&descriptor, &device) != VERNON_HAL_OK) {
        return Err(utils::format("Failed to create {}: {}", what, halLastError("unknown error")));
    }
    return Ok(device);
}

} // namespace

void setDevicePreference(const DevicePreference &preference) { preferredDevice() = preference; }

const DevicePreference &devicePreference() { return preferredDevice(); }

Result<Unit, std::string> selectDevice(DevicePreference &preference, std::string_view name) {
    struct Device {
        std::string_view name;
        DeviceBackend backend;
        Option<ApiVersion> max_version;
        bool cooked;
    };
    static const std::array<Device, 5> devices{{
        {"opengl", DeviceBackend::OpenGL, none, cooks_opengl},
        {"opengl33", DeviceBackend::OpenGL, ApiVersion{3, 3}, cooks_opengl},
        {"vulkan", DeviceBackend::Vulkan, none, cooks_vulkan},
        {"directx", DeviceBackend::DirectX, none, cooks_directx},
        {"metal", DeviceBackend::Metal, none, cooks_metal},
    }};
    for (const Device &device : devices) {
        if (device.name != name) {
            continue;
        }
        if (!device.cooked) {
            return Err(utils::format("this build cooks no {} Programs; reconfigure with VERNON_RUNTIME_BACKENDS="
                                     "ALL_AVAILABLE or VERNON_GRAPHICS_BACKEND naming it",
                                     name));
        }
        preference.backend = device.backend;
        preference.max_version = device.max_version;
        return Ok(unit);
    }
    return Err(utils::format("{} names no device; use opengl, opengl33, vulkan, directx or metal", name));
}

void Runtime::makeProgramContextCurrent(void *user_data) {
    auto *runtime = static_cast<program::ProgramRuntimeState *>(user_data);
    SDL_GL_MakeCurrent(static_cast<SDL_Window *>(runtime->window()),
                       reinterpret_cast<SDL_GLContext>(runtime->graphicsContext()));
}

void *Runtime::programOpenGLProcAddress(void *, const char *name) {
    return reinterpret_cast<void *>(SDL_GL_GetProcAddress(name));
}

Runtime &Runtime::instance() {
    static Runtime runtime;
    return runtime;
}

void Runtime::addPreShutdownHook(Hook hook) {
    const std::lock_guard<std::mutex> lock(hookMutex());
    preShutdownHooks().push_back(std::move(hook));
}

void Runtime::addFrameEndHook(Hook hook) {
    const std::lock_guard<std::mutex> lock(hookMutex());
    frameEndHooks().push_back(std::move(hook));
}

Result<Unit, std::string> Runtime::initialize(DeviceBackend backend) {
    if (initialized()) {
        return Err("Runtime is already initialized");
    }
    switch (backend) {
    case DeviceBackend::OpenGL:
        return initializeOpenGL();
    case DeviceBackend::Vulkan:
        return initializeOwned(VERNON_RUNTIME_VULKAN, "a Vulkan device");
    case DeviceBackend::DirectX:
        return initializeOwned(VERNON_RUNTIME_DIRECTX12, "a DirectX 12 device");
    case DeviceBackend::Metal:
        return initializeOwned(VERNON_RUNTIME_METAL, "a Metal device");
    default:
        return Err("Unsupported device backend");
    }
}

Result<Unit, std::string> Runtime::initializeOwned(VernonRuntimeBackend backend, const char *what) {
    Runtime &runtime = instance();
    VernonHalDeviceDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    descriptor.backend = backend;
    descriptor.flags = deviceFlags(devicePreference());
    auto device = createDevice(descriptor, what);
    if (!device) {
        return Err(std::move(device).unwrap_err());
    }
    runtime.owner_thread_ = std::this_thread::get_id();
    runtime.program_runtime_ = std::make_shared<program::ProgramRuntimeState>(device.unwrap(), backend);
    return Ok(unit);
}

Result<Unit, std::string> Runtime::initializeOpenGL() {
    Runtime &runtime = instance();
    void *window = SDL_GL_GetCurrentWindow();
    void *gl_context = SDL_GL_GetCurrentContext();
    if (window == nullptr || gl_context == nullptr) {
        return Err("Program runtime requires a current SDL OpenGL context");
    }
    auto program_state =
        std::make_shared<program::ProgramRuntimeState>(nullptr, VERNON_RUNTIME_OPENGL, window, gl_context);
    opengl::OpenGLContextHooks hooks{};
    hooks.user_data = program_state.get();
    hooks.make_current = &Runtime::makeProgramContextCurrent;
    hooks.get_proc_address = &Runtime::programOpenGLProcAddress;
    const VernonOpenGLContextCallbacks callbacks = opengl::openGLContextCallbacks(hooks);
    const DevicePreference &preference = devicePreference();
    VernonHalDeviceDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    descriptor.backend = VERNON_RUNTIME_OPENGL;
    descriptor.opengl = &callbacks;
    descriptor.flags =
        deviceFlags(preference) | (preference.owns_debug_output ? VERNON_HAL_DEVICE_OPENGL_OWNS_DEBUG_OUTPUT : 0U);
    auto device = createDevice(descriptor, "the OpenGL device");
    if (!device) {
        return Err(std::move(device).unwrap_err());
    }
    program_state->setDevice(device.unwrap());
    runtime.owner_thread_ = std::this_thread::get_id();
    runtime.program_runtime_ = std::move(program_state);
    return Ok(unit);
}

void Runtime::assertOwnerThread() const {
#ifndef NDEBUG
    assert(program_runtime_ == nullptr || owner_thread_ == std::this_thread::get_id());
#endif
}

void Runtime::flush() {
    Runtime &runtime = instance();
    if (!initialized()) {
        return;
    }
    runtime.assertOwnerThread();
    for (Hook &hook : copyHooks(frameEndHooks())) {
        if (hook) {
            hook();
        }
    }
}

void Runtime::shutdown() {
    Runtime &runtime = instance();
    if (!initialized()) {
        return;
    }
    runtime.assertOwnerThread();
    for (Hook &hook : copyHooks(preShutdownHooks())) {
        if (hook) {
            hook();
        }
    }
    // The state destroys the device; a holder that outlives shutdown keeps it, and its resources, alive.
    if (runtime.program_runtime_.use_count() != 1) {
        utils::println("Runtime::shutdown: the Program runtime is still held, so its HAL device outlives shutdown");
        assert(false && "release every Program runtime holder before Runtime::shutdown");
    }
    runtime.program_runtime_.reset();
    runtime.owner_thread_ = {};
}

bool Runtime::initialized() { return instance().program_runtime_ != nullptr; }

VernonHalDevice *Runtime::halDevice() {
    Runtime &runtime = instance();
    assert(initialized());
    runtime.assertOwnerThread();
    return runtime.program_runtime_->device();
}

VernonRuntimeContext &Runtime::programRuntime() {
    Runtime &runtime = instance();
    assert(initialized() && runtime.program_runtime_ != nullptr);
    runtime.assertOwnerThread();
    return *runtime.program_runtime_->context();
}

program::SharedProgramRuntime Runtime::programRuntimeState() {
    Runtime &runtime = instance();
    assert(initialized() && runtime.program_runtime_ != nullptr);
    runtime.assertOwnerThread();
    return runtime.program_runtime_;
}

} // namespace vernon::backend

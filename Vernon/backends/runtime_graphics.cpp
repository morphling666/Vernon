#include "backends/OpenGL/opengl_bootstrap.h"
#include "backends/OpenGL/opengl_impl.h"
#include "backends/runtime.h"
#include "utils/format.hpp"

#include <SDL3/SDL.h>
#include <array>
#include <cassert>
#include <mutex>

namespace vernon::backend {
namespace {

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

/// Set before the context's window is created: windows that later present with the context are created under the same
/// attributes, so their pixel formats match it.
void setOpenGLAttributes() {
    // before create window, we cannot safely get version, at least 3.3 as window hint
    OpenGLVersionInfo info{330, 330, 3, 3};
#if defined(IMGUI_IMPL_OPENGL_ES2)
    // GL ES 2.0 + GLSL 100 (WebGL 1.0)
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, 0);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 2);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
#elif defined(IMGUI_IMPL_OPENGL_ES3)
    info = OpenGLVersionInfo{300, 300, 3, 0};
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, 0);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
#elif defined(__APPLE__)
    // GL 3.3 Core + GLSL 330
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, SDL_GL_CONTEXT_FORWARD_COMPATIBLE_FLAG); // Always required on Mac
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, static_cast<int>(info.major));
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, static_cast<int>(info.minor));
#else
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, 0);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
#endif
    (void)info;
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
    SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 8);
}

Result<SDL_GLContextState *, std::string> createOpenGLContext(SDL_Window *window, const DevicePreference &preference) {
    SDL_GLContextState *context = nullptr;
#if defined(IMGUI_IMPL_OPENGL_ES2) || defined(IMGUI_IMPL_OPENGL_ES3) || defined(__APPLE__)
    (void)preference;
    context = SDL_GL_CreateContext(window);
#else
    // Drivers such as NVIDIA's create exactly the core version requested, so the newest is asked for first: the frame
    // graph's high tier needs the compute shaders of 4.3.
    constexpr std::array<ApiVersion, 5> core_versions{{{4, 6}, {4, 5}, {4, 4}, {4, 3}, {3, 3}}};
    for (const ApiVersion &version : core_versions) {
        if (preference.max_version && !(version <= *preference.max_version)) {
            continue;
        }
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, static_cast<int>(version.major));
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, static_cast<int>(version.minor));
        context = SDL_GL_CreateContext(window);
        if (context != nullptr) {
            break;
        }
    }
#endif
    if (context == nullptr) {
        return Err(utils::format("SDL_GL_CreateContext(): {}", SDL_GetError()));
    }
    SDL_GL_MakeCurrent(window, context);
#if defined(IMGUI_IMPL_OPENGL_ES2) || defined(IMGUI_IMPL_OPENGL_ES3)
    const bool loaded = gladLoadGLES2(SDL_GL_GetProcAddress) != 0;
#else
    const bool loaded = gladLoadGL(SDL_GL_GetProcAddress) != 0;
#endif
    if (!loaded) {
        SDL_GL_DestroyContext(context);
        return Err(std::string("Failed to load the OpenGL functions"));
    }
    return Ok(context);
}

} // namespace

void Runtime::makeProgramContextCurrent(void *user_data) {
    auto *runtime = static_cast<DeviceRuntime *>(user_data);
    SDL_GL_MakeCurrent(static_cast<SDL_Window *>(runtime->window()),
                       reinterpret_cast<SDL_GLContext>(runtime->graphicsContext()));
}

void *Runtime::programOpenGLProcAddress(void *, const char *name) {
    return reinterpret_cast<void *>(SDL_GL_GetProcAddress(name));
}

void Runtime::addPreShutdownHook(Hook hook) {
    const std::lock_guard<std::mutex> lock(hookMutex());
    preShutdownHooks().push_back(std::move(hook));
}

void Runtime::addFrameEndHook(Hook hook) {
    const std::lock_guard<std::mutex> lock(hookMutex());
    frameEndHooks().push_back(std::move(hook));
}

Result<Unit, std::string> Runtime::initialize(const DevicePreference &preference) {
    if (initialized()) {
        return Err("Runtime is already initialized");
    }
    const DeviceBackend backend = preference.backend;
    Result<Unit, std::string> initialized = Ok(unit);
    switch (backend) {
    case DeviceBackend::OpenGL:
        initialized = initializeOpenGL(VERNON_RUNTIME_OPENGL, preference);
        break;
    case DeviceBackend::OpenGLES:
        initialized = initializeOpenGL(VERNON_RUNTIME_OPENGL_ES, preference);
        break;
    case DeviceBackend::Vulkan:
        initialized = initializeOwned(VERNON_RUNTIME_VULKAN, preference, "a Vulkan device");
        break;
    case DeviceBackend::DirectX:
        initialized = initializeOwned(VERNON_RUNTIME_DIRECTX12, preference, "a DirectX 12 device");
        break;
    case DeviceBackend::Metal:
        initialized = initializeOwned(VERNON_RUNTIME_METAL, preference, "a Metal device");
        break;
    case DeviceBackend::Cpu:
    case DeviceBackend::Cuda:
        return Err("the CPU and CUDA are no graphics devices; their Programs reach them through deviceRuntimeFor");
    }
    if (initialized) {
        instance().graphics_backend_ = backend;
    }
    return initialized;
}

Result<Unit, std::string> Runtime::initializeOpenGL(VernonRuntimeBackend target, const DevicePreference &preference) {
    Runtime &runtime = instance();
    if (!SDL_InitSubSystem(SDL_INIT_VIDEO)) {
        return Err(utils::format("SDL_InitSubSystem(): {}", SDL_GetError()));
    }
    setOpenGLAttributes();
    SDL_Window *window = SDL_CreateWindow("Vernon OpenGL device", 1, 1, SDL_WINDOW_HIDDEN | SDL_WINDOW_OPENGL);
    if (window == nullptr) {
        std::string error = utils::format("SDL_CreateWindow(): {}", SDL_GetError());
        SDL_QuitSubSystem(SDL_INIT_VIDEO);
        return Err(std::move(error));
    }
    auto gl_context = createOpenGLContext(window, preference);
    if (!gl_context) {
        SDL_DestroyWindow(window);
        SDL_QuitSubSystem(SDL_INIT_VIDEO);
        return Err(std::move(gl_context).unwrap_err());
    }
    auto program_state = std::make_shared<DeviceRuntime>(nullptr, target, window, gl_context.unwrap());
    opengl::OpenGLContextHooks hooks{};
    hooks.user_data = program_state.get();
    hooks.make_current = &Runtime::makeProgramContextCurrent;
    hooks.get_proc_address = &Runtime::programOpenGLProcAddress;
    const VernonOpenGLContextCallbacks callbacks = opengl::openGLContextCallbacks(hooks);
    VernonHalDeviceDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    descriptor.backend = target;
    descriptor.opengl = &callbacks;
    descriptor.flags = preference.owns_debug_output ? VERNON_HAL_DEVICE_OPENGL_OWNS_DEBUG_OUTPUT : 0U;
    auto device = createDevice(descriptor, preference, "the OpenGL device");
    if (!device) {
        SDL_GL_DestroyContext(gl_context.unwrap());
        SDL_DestroyWindow(window);
        SDL_QuitSubSystem(SDL_INIT_VIDEO);
        return Err(std::move(device).unwrap_err());
    }
    program_state->setDevice(device.unwrap());
    runtime.gl_window_ = window;
    runtime.gl_context_ = gl_context.unwrap();
    runtime.owner_thread_ = std::this_thread::get_id();
    runtime.graphics_runtime_ = std::move(program_state);
    return Ok(unit);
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
    if (runtime.graphics_runtime_.use_count() != 1) {
        utils::println("Runtime::shutdown: the graphics device is still held, so it outlives shutdown");
        assert(false && "release every graphics device holder before Runtime::shutdown");
    }
    runtime.graphics_runtime_.reset();
    // The device is destroyed first, with its context current, and only then the context and its window.
    if (runtime.gl_context_ != nullptr) {
        SDL_GL_DestroyContext(runtime.gl_context_);
        SDL_DestroyWindow(runtime.gl_window_);
        SDL_QuitSubSystem(SDL_INIT_VIDEO);
        runtime.gl_context_ = nullptr;
        runtime.gl_window_ = nullptr;
    }
    runtime.owner_thread_ = {};
}

SDL_GLContextState *Runtime::openGLContext() { return instance().gl_context_; }

} // namespace vernon::backend

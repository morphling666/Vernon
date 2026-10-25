#include "backends/runtime.h"

#include "backends/OpenGL/opengl_bootstrap.h"
#include "backends/OpenGL/opengl_impl.h"
#include "utils/format.hpp"

#include <SDL3/SDL.h>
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

DevicePreference &preferredDevice() {
    static DevicePreference preference;
    return preference;
}

} // namespace

void setDevicePreference(const DevicePreference &preference) { preferredDevice() = preference; }

const DevicePreference &devicePreference() { return preferredDevice(); }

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
    Runtime &runtime = instance();
    if (initialized()) {
        return Err("Runtime is already initialized");
    }
    if (backend != DeviceBackend::OpenGL) {
        return Err("Unsupported device backend");
    }
    runtime.owner_thread_ = std::this_thread::get_id();
    runtime.program_window_ = SDL_GL_GetCurrentWindow();
    runtime.program_gl_context_ = SDL_GL_GetCurrentContext();
    if (runtime.program_window_ == nullptr || runtime.program_gl_context_ == nullptr) {
        runtime.owner_thread_ = {};
        return Err("Program runtime requires a current SDL OpenGL context");
    }
    auto program_state = std::make_shared<program::ProgramRuntimeState>(
        nullptr, VERNON_RUNTIME_OPENGL, runtime.program_window_, runtime.program_gl_context_);
    opengl::OpenGLDeviceCreateInfo create_info{};
    create_info.window = runtime.program_window_;
    create_info.gl_context = runtime.program_gl_context_;
    create_info.callback_user_data = program_state.get();
    create_info.make_current = &Runtime::makeProgramContextCurrent;
    create_info.get_proc_address = &Runtime::programOpenGLProcAddress;
    const DevicePreference &preference = devicePreference();
    create_info.flags = (preference.validation ? VERNON_RHI_DEVICE_VALIDATION : 0U) |
                        (preference.labels ? VERNON_RHI_DEVICE_LABELS : 0U) |
                        (preference.owns_debug_output ? VERNON_RHI_DEVICE_OPENGL_OWNS_DEBUG_OUTPUT : 0U);
    auto created = opengl::createRhiDevice(create_info);
    if (!created) {
        runtime.owner_thread_ = {};
        runtime.program_window_ = nullptr;
        runtime.program_gl_context_ = nullptr;
        return Err(std::move(created).unwrap_err());
    }
    runtime.rhi_device_ = std::move(created).unwrap();
    VernonRuntimeContext *program_runtime =
        vernonRuntimeCreateForRhiDevice(VERNON_RUNTIME_OPENGL, runtime.rhi_device_, nullptr);
    if (program_runtime == nullptr) {
        vernonRhiDestroyDevice(runtime.rhi_device_);
        runtime.rhi_device_ = {static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX), 0};
        runtime.owner_thread_ = {};
        runtime.program_window_ = nullptr;
        runtime.program_gl_context_ = nullptr;
        return Err("Failed to initialize external OpenGL Program runtime");
    }
    program_state->setContext(program_runtime);
    runtime.program_runtime_ = std::move(program_state);
    return Ok(unit);
}

void Runtime::assertOwnerThread() const {
#ifndef NDEBUG
    assert(rhi_device_.index == VERNON_RHI_INVALID_HANDLE_INDEX || owner_thread_ == std::this_thread::get_id());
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
    runtime.program_runtime_.reset();
    runtime.program_window_ = nullptr;
    runtime.program_gl_context_ = nullptr;
    // A surviving device is leaked and makes the RHI device registry abort at process exit.
    if (vernonRhiDestroyDevice(runtime.rhi_device_) != VERNON_RHI_STATUS_OK) {
        utils::println("Runtime::shutdown: RHI device still owns child resources and was not destroyed");
        assert(false && "release every RHI resource before Runtime::shutdown");
    }
    runtime.rhi_device_ = {static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX), 0};
    runtime.owner_thread_ = {};
}

bool Runtime::initialized() { return instance().rhi_device_.index != VERNON_RHI_INVALID_HANDLE_INDEX; }

VernonRhiDevice Runtime::rhiDevice() {
    Runtime &runtime = instance();
    assert(initialized());
    runtime.assertOwnerThread();
    return runtime.rhi_device_;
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

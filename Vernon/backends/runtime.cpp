#include "backends/runtime.h"

#include "backends/hal_error.h"
#include "utils/format.hpp"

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
#if defined(VERNON_HAS_CUDA_RUNTIME)
constexpr bool cooks_cuda = true;
#else
constexpr bool cooks_cuda = false;
#endif

DevicePreference &preferredDevice() {
    static DevicePreference preference;
    return preference;
}

} // namespace

bool isGraphicsTarget(VernonRuntimeBackend target) {
    return target == VERNON_RUNTIME_OPENGL || target == VERNON_RUNTIME_OPENGL_ES || target == VERNON_RUNTIME_VULKAN ||
           target == VERNON_RUNTIME_DIRECTX12 || target == VERNON_RUNTIME_METAL;
}

void setDevicePreference(const DevicePreference &preference) { preferredDevice() = preference; }

const DevicePreference &devicePreference() { return preferredDevice(); }

Result<Unit, std::string> selectDevice(DevicePreference &preference, std::string_view name) {
    struct Device {
        std::string_view name;
        DeviceBackend backend;
        Option<ApiVersion> max_version;
        bool cooked;
    };
    static const std::array<Device, 7> devices{{
        {"cpu", DeviceBackend::Cpu, none, true},
        {"cuda", DeviceBackend::Cuda, none, cooks_cuda},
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
#if defined(__APPLE__)
        if (device.max_version) {
            return Err(utils::format("{} cannot be capped on macOS, which creates a 4.1 core context whatever version "
                                     "is asked for",
                                     name));
        }
#endif
        preference.backend = device.backend;
        preference.max_version = device.max_version;
        return Ok(unit);
    }
    return Err(utils::format("{} names no device; use cpu, cuda, opengl, opengl33, vulkan, directx or metal", name));
}

DeviceRole deviceRole(DeviceBackend backend) {
    switch (backend) {
    case DeviceBackend::Cpu:
        return DeviceRole::Host;
    case DeviceBackend::Cuda:
        return DeviceRole::Compute;
    default:
        return DeviceRole::Graphics;
    }
}

Runtime &Runtime::instance() {
    // Never destroyed: a process that exits without `shutdown` would otherwise destroy the device during static
    // destruction, after the HAL statics its objects unregister from. Only `shutdown` tears it down.
    static Runtime *runtime = new Runtime();
    return *runtime;
}

Result<VernonHalDevice *, std::string> Runtime::createDevice(VernonHalDeviceDescriptor descriptor,
                                                             const DevicePreference &preference, const char *what) {
    descriptor.flags |= (preference.validation ? VERNON_HAL_DEVICE_VALIDATION : 0U) |
                        (preference.labels ? VERNON_HAL_DEVICE_LABELS : 0U);
    VernonHalDevice *device = nullptr;
    if (vernonHalCreateDevice(&descriptor, &device) != VERNON_HAL_OK) {
        return Err(utils::format("Failed to create {}: {}", what, halLastError("unknown error")));
    }
    return Ok(device);
}

Result<Unit, std::string> Runtime::initializeOwned(VernonRuntimeBackend backend, const DevicePreference &preference,
                                                   const char *what) {
    Runtime &runtime = instance();
    VernonHalDeviceDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    descriptor.backend = backend;
    auto device = createDevice(descriptor, preference, what);
    if (!device) {
        return Err(std::move(device).unwrap_err());
    }
    runtime.owner_thread_ = std::this_thread::get_id();
    runtime.graphics_runtime_ = std::make_shared<DeviceRuntime>(device.unwrap(), backend);
    return Ok(unit);
}

void Runtime::assertOwnerThread() const {
#ifndef NDEBUG
    assert(graphics_runtime_ == nullptr || owner_thread_ == std::this_thread::get_id());
#endif
}

bool Runtime::initialized() { return instance().graphics_runtime_ != nullptr; }

DeviceBackend Runtime::graphicsBackend() {
    assert(initialized());
    return instance().graphics_backend_;
}

Result<SharedDeviceRuntime, std::string> Runtime::deviceRuntimeFor(VernonRuntimeBackend target) {
    Runtime &runtime = instance();
    if (isGraphicsTarget(target)) {
        if (!initialized()) {
            return Err("the process has no graphics device to run a graphics Program on");
        }
        runtime.assertOwnerThread();
        return Ok(runtime.graphics_runtime_->backend() == target ? runtime.graphics_runtime_ : SharedDeviceRuntime{});
    }
    if (target != VERNON_RUNTIME_CPU && target != VERNON_RUNTIME_CUDA) {
        return Err("no device runs Programs cooked for that target");
    }
    const std::lock_guard<std::mutex> lock(runtime.compute_mutex_);
    SharedDeviceRuntime &slot = target == VERNON_RUNTIME_CPU ? runtime.cpu_runtime_ : runtime.cuda_runtime_;
    if (slot == nullptr) {
        const char *what = target == VERNON_RUNTIME_CPU ? "the CPU device" : "the CUDA device";
        if (target == VERNON_RUNTIME_CUDA) {
            const VernonRuntimeCapabilities capabilities = vernonRuntimeGetCapabilities(VERNON_RUNTIME_CUDA);
            if (!capabilities.available) {
                const VernonStringView diagnostic = capabilities.diagnostic;
                return Err("the CUDA device is unavailable: " + (diagnostic.data != nullptr
                                                                     ? std::string(diagnostic.data, diagnostic.size)
                                                                     : std::string()));
            }
        }
        VernonHalDeviceDescriptor descriptor{};
        descriptor.struct_size = sizeof(descriptor);
        descriptor.backend = target;
        auto device = createDevice(descriptor, DevicePreference{}, what);
        if (!device) {
            return Err(std::move(device).unwrap_err());
        }
        slot = std::make_shared<DeviceRuntime>(device.unwrap(), target);
    }
    return Ok(slot);
}

VernonHalDevice *Runtime::halDevice() {
    Runtime &runtime = instance();
    assert(initialized());
    runtime.assertOwnerThread();
    return runtime.graphics_runtime_->device();
}

VernonRuntimeContext &Runtime::programRuntime() {
    Runtime &runtime = instance();
    assert(initialized() && runtime.graphics_runtime_ != nullptr);
    runtime.assertOwnerThread();
    return *runtime.graphics_runtime_->context();
}

SharedDeviceRuntime Runtime::graphicsDeviceRuntime() {
    Runtime &runtime = instance();
    assert(initialized() && runtime.graphics_runtime_ != nullptr);
    runtime.assertOwnerThread();
    return runtime.graphics_runtime_;
}

} // namespace vernon::backend

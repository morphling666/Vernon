#include "application.h"
#include "app/asset_bootstrap.h"
#include "asset/asset_service.h"
#include "backends/runtime.h"
#include "render/frame/render_graph.h"
#include "utils/format.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>

namespace vernon {

Result<Application::Services, std::string> Application::Services::start(const backend::DevicePreference &device) {
    if (backend::Runtime::initialized() || asset::AssetService::initialized()) {
        return Err(std::string("the process runs another application, which holds the devices and the assets"));
    }
    if (backend::deviceRole(device.backend) == backend::DeviceRole::Graphics) {
        if (auto initialized = backend::Runtime::initialize(device); !initialized) {
            return Err(std::move(initialized).unwrap_err());
        }
    }
    auto config = createEngineAssetConfig();
    if (!config) {
        backend::Runtime::shutdown();
        return Err("the asset service: " + std::move(config).unwrap_err());
    }
    if (auto assets = asset::AssetService::init(std::move(config).unwrap()); !assets) {
        backend::Runtime::shutdown();
        return Err("the asset service: " + std::move(assets).unwrap_err());
    }
    Services services;
    services.started_ = true;
    return Ok(std::move(services));
}

Application::Services Application::Services::startOrPanic(const backend::DevicePreference &device) {
    auto started = start(device);
    if (!started) {
        VERNON_PANIC("Failed to start the application's services: {}", started.unwrap_err());
    }
    return std::move(started).unwrap();
}

Application::Services::~Services() {
    if (started_) {
        asset::AssetService::destroy();
        backend::Runtime::shutdown();
    }
}

Application::Application(Services services, const ApplicationConfig &config)
    : services_(std::move(services)), fixed_frame_step_(config.fixed_frame_step) {
    frame_stats_.enabled = config.frame_stats;
}

Result<std::unique_ptr<Application>, std::string> Application::create(ApplicationConfig config) {
    auto services = Services::start(config.device);
    if (!services) {
        return Err(std::move(services).unwrap_err());
    }
    std::unique_ptr<Application> app(new Application(std::move(services).unwrap(), config));
    if (config.window) {
        if (auto opened = app->openWindow(*config.window); !opened) {
            return Err(std::move(opened).unwrap_err());
        }
    }
    return Ok(std::move(app));
}

Application::Application(ApplicationConfig config) : Application(Services::startOrPanic(config.device), config) {
    if (!config.window) {
        return;
    }
    if (auto opened = openWindow(*config.window); !opened) {
        VERNON_PANIC("{}", opened.unwrap_err());
    }

#ifdef __EMSCRIPTEN__
    EMSCRIPTEN_MAINLOOP_BEGIN {
        if (auto updated = update(); updated.is_err()) {
            VERNON_PANIC("{}", updated.unwrap_err());
        }
    }
    EMSCRIPTEN_MAINLOOP_END
#endif
}

Result<GUI *, std::string> Application::openWindow(const GUIConfig &config) {
    if (gui_ != nullptr) {
        return Err(std::string("the application has a window already"));
    }
    if (!backend::Runtime::initialized()) {
        return Err(std::string("the application has no graphics device to present a window on; its device is the "
                               "CPU or CUDA"));
    }
    gui_ = std::make_unique<GUI>(config);
    return Ok(gui_.get());
}

bool Application::shouldClose() const {
    if (gui_) {
        return gui_->shouldClose();
    }
    return false;
}

Result<Unit, std::string> Application::update() {
    if (!frame_stats_.enabled) {
        return frame();
    }
    const auto begin = std::chrono::steady_clock::now();
    const u64 waited = render::frameRetireWaitNanoseconds();
    auto framed = frame();
    FrameStats &stats = frame_stats_;
    const auto elapsed = std::chrono::steady_clock::now() - begin;
    stats.elapsed += elapsed;
    stats.longest = std::max(stats.longest, elapsed);
    stats.waited += render::frameRetireWaitNanoseconds() - waited;
    if (++stats.frames % frame_stats_window == 0) {
        const f64 frame_us = std::chrono::duration<f64, std::micro>(stats.elapsed).count() / frame_stats_window;
        const f64 wait_us = static_cast<f64>(stats.waited) / 1000.0 / frame_stats_window;
        const f64 longest_us = std::chrono::duration<f64, std::micro>(stats.longest).count();
        std::fprintf(
            stderr, "[frame-stats] frames %llu-%llu: frame %.1f us wait %.1f us host %.1f us longest %.1f us\n",
            static_cast<unsigned long long>(stats.frames - frame_stats_window),
            static_cast<unsigned long long>(stats.frames - 1), frame_us, wait_us, frame_us - wait_us, longest_us);
        stats.elapsed = {};
        stats.longest = {};
        stats.waited = 0;
    }
    return framed;
}

Result<Unit, std::string> Application::frame() {
    if (gui_) {
        gui_->beginFrame();
    }

    const TimePoint now = std::chrono::high_resolution_clock::now();
    // The first update starts the clock, so it advances nothing even under a fixed frame step.
    const Duration step = !last_update_ ? Duration{0} : fixed_frame_step_ ? *fixed_frame_step_ : now - *last_update_;
    last_update_ = now;
    auto ran = schedule_.run(step);

    if (gui_) {
        gui_->endFrame();
    }
    return ran;
}

Result<Unit, std::string> Application::run() {
    while (!shouldClose()) {
        if (auto updated = update(); updated.is_err()) {
            return updated;
        }
    }
    return Ok(unit);
}

Application::~Application() {
    schedule_.clear();
    gui_.reset();
}

} // namespace vernon

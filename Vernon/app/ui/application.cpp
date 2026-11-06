#include "application.h"
#include "render/frame/render_graph.h"
#include "utils/format.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>

namespace vernon {

Application::Application(std::string name, int width, int height, const GUIConfig &config) {
    addGUI(std::move(name), width, height, config);

#ifdef __EMSCRIPTEN__
    EMSCRIPTEN_MAINLOOP_BEGIN {
        if (auto updated = update(); updated.is_err()) {
            VERNON_PANIC("{}", updated.unwrap_err());
        }
    }
    EMSCRIPTEN_MAINLOOP_END
#endif
}

GUI &Application::addGUI(std::string name, int width, int height, const GUIConfig &config) {
    VERNON_EXPECT(gui_ == nullptr, "Application supports only one graphics environment");
    gui_ = std::make_unique<GUI>(std::move(name), width, height, config);
    return *gui_;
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

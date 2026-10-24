#include "application.h"
#include "utils/format.hpp"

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

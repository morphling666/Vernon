#include "application.h"
#include "utils/format.hpp"

namespace vernon {

Application::Application(std::string name, int width, int height, const GUIConfig &config) {
    addGUI(std::move(name), width, height, config);

#ifdef __EMSCRIPTEN__
    EMSCRIPTEN_MAINLOOP_BEGIN {
        if (gui_) {
            gui_->update();
        }

        system_graph_.execute();

        if (gui_) {
            gui_->postUpdate();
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

void Application::removeSystem(SystemBase *system) { system_graph_.removeSystem(system); }

void Application::addDependency(SystemBase *depender, SystemBase *dependee) {
    system_graph_.addDependency(depender, dependee);
}

bool Application::shouldClose() const {
    if (gui_) {
        return gui_->shouldClose();
    }
    return false;
}

void Application::update() {
    if (gui_) {
        gui_->update();
    }

    system_graph_.execute();

    if (gui_) {
        gui_->postUpdate();
    }
}

void Application::run() {
    while (!shouldClose()) {
        update();
    }
}

Application::~Application() {
    system_graph_.reset();
    gui_.reset();
}

} // namespace vernon
#include "py_gui.h"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "imgui_internal.h"
#include "logger/logger.h"
#include "scene/assets.h"

#include <fstream>
#include <iostream>
#include <sstream>
#include <stdio.h>
#define GL_SILENCE_DEPRECATION
#if defined(IMGUI_IMPL_OPENGL_ES2)
#include <GLES2/gl2.h>
#endif
#define GLFW_INCLUDE_GLCOREARB
#include <GLFW/glfw3.h> // Will drag system OpenGL headers

namespace vernon {

UIElementHandle PyGUI::buildWindow(std::string name) {
    auto *window = gui_->buildElement<Window>(std::move(name));
    return window->handle();
}

UIElementHandle PyGUI::buildWidget(std::string name) {
    auto *widget = gui_->buildElement<Widget>(std::move(name));
    return widget->handle();
}

UIElementHandle PyGUI::buildText(std::string content) {
    Text *text = gui_->buildElement<Text>(content);
    return text->handle();
}

void PyGUI::addChild(UIElementHandle parent, UIElementHandle child) { gui_->buildDependency(child, parent); }

bool PyGUI::shouldClose() const { return gui_->shouldClose(); }

void PyGUI::update() { gui_->update(); }

void PyGUI::postUpdate() { gui_->postUpdate(); }

void PyGUI::setGUI(GUI *gui) { gui_ = gui; }

GUI &PyGUI::getGUI() { return *gui_; }

class PySystem : public SystemBase {
public:
    PySystem(Duration tick = 20ms) { tick_interval = tick; }
    void setUpdateCallback(py::function callback) { update_callback_ = std::move(callback); }
    void setFixedUpdateCallback(py::function callback) { fixed_update_callback_ = std::move(callback); }
    void update() override { update_callback_(); }
    void fixedUpdate() override { fixed_update_callback_(); }

private:
    py::function update_callback_;
    py::function fixed_update_callback_;
};

void PyApplication::addGUI(std::string name, int width, int height, PyGUI *gui_wrapper) {
    GUI &gui = app_.addGUI(std::move(name), width, height);
    // enable docking
    gui.buildElement<DockSpace>();
    gui_wrapper->setGUI(&gui);
}

PySystemHandle PyApplication::addSystem(const py::list &deps, float tick) {
    systems_[cur_system_id_] = app_.addSystem<PySystem>(Duration(tick));
    for (const auto &handle : deps) {
        int id = handle.cast<int>();
        app_.addDependency(systems_[id], systems_[cur_system_id_]);
    }
    return cur_system_id_++;
}

void PyApplication::setUpdateCallback(PySystemHandle system, py::function callback) {
    auto iter = systems_.find(system);
    if (iter != systems_.end()) {
        iter->second->setUpdateCallback(std::move(callback));
    }
}

void PyApplication::setFixedUpdateCallback(PySystemHandle system, py::function callback) {
    auto iter = systems_.find(system);
    if (iter != systems_.end()) {
        iter->second->setFixedUpdateCallback(std::move(callback));
    }
}

void PyApplication::removeSystem(PySystemHandle system) {
    auto iter = systems_.find(system);
    if (iter != systems_.end()) {
        app_.removeSystem(iter->second);
        systems_.erase(system);
    }
}

void PyApplication::run() { app_.run(); }

} // namespace vernon
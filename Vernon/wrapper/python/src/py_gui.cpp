#include "py_gui.h"

namespace vernon {

void PyGUI::addChild(UIElementHandle parent, UIElementHandle child) { gui_->buildDependency(child, parent); }

bool PyGUI::shouldClose() const { return gui_->shouldClose(); }

void PyGUI::update() { gui_->update(); }

void PyGUI::postUpdate() { gui_->postUpdate(); }

void PyGUI::setGUI(GUI *gui, DockSpace *dock_space) {
    gui_ = gui;
    dock_space_ = dock_space;
}

GUI &PyGUI::getGUI() { return *gui_; }

DockSpace &PyGUI::getDockSpace() { return *dock_space_; }

class PySystem : public SystemBase {
public:
    PySystem(Duration tick = 20ms) { tick_interval = tick; }
    void setUpdateCallback(nanobind::callable callback) { update_callback_ = std::move(callback); }
    void setFixedUpdateCallback(nanobind::callable callback) { fixed_update_callback_ = std::move(callback); }
    void update() override { update_callback_(); }
    void fixedUpdate() override { fixed_update_callback_(); }

private:
    nanobind::callable update_callback_;
    nanobind::callable fixed_update_callback_;
};

void PyApplication::addGUI(std::string name, int width, int height, PyGUI *gui_wrapper) {
    GUI &gui = app_.addGUI(std::move(name), width, height);
    gui_wrapper->setGUI(&gui, gui.buildDockSpace());
}

PySystemHandle PyApplication::addSystem(const nanobind::list &deps, float tick) {
    systems_[cur_system_id_] = app_.addSystem<PySystem>(Duration(tick));
    for (const nanobind::handle handle : deps) {
        const int id = nanobind::cast<int>(handle);
        app_.addDependency(systems_[id], systems_[cur_system_id_]);
    }
    return cur_system_id_++;
}

void PyApplication::setUpdateCallback(PySystemHandle system, nanobind::callable callback) {
    auto iter = systems_.find(system);
    if (iter != systems_.end()) {
        iter->second->setUpdateCallback(std::move(callback));
    }
}

void PyApplication::setFixedUpdateCallback(PySystemHandle system, nanobind::callable callback) {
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

void PyApplication::shutdown() {
    app_.removeAllSystems();
    systems_.clear();
}

} // namespace vernon
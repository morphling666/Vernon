#ifndef VERNON_PYTHON_GUI_H
#define VERNON_PYTHON_GUI_H

#include "arch/ui_system/application.h"

#include <nanobind/nanobind.h>

#include <string>
#include <unordered_map>

namespace vernon {

class PyGUI {
public:
    PyGUI() = default;
    void addChild(UIElementHandle parent, UIElementHandle child);
    bool shouldClose() const;
    void update();
    void postUpdate();
    void setGUI(GUI *gui, DockSpace *dock_space);
    GUI &getGUI();
    /// The dock space over the GUI's main window.
    DockSpace &getDockSpace();

private:
    GUI *gui_{nullptr};
    DockSpace *dock_space_{nullptr};
};

using PySystemHandle = int;
class PySystem;

class PyApplication {
public:
    PyApplication() = default;
    void addGUI(std::string name, int width, int height, PyGUI *gui_wrapper);
    PySystemHandle addSystem(const nanobind::list &deps, float tick);
    void setUpdateCallback(PySystemHandle system, nanobind::callable callback);
    void setFixedUpdateCallback(PySystemHandle system, nanobind::callable callback);
    void removeSystem(PySystemHandle system);
    void run();
    /// Removes every system. Their Python callbacks may own objects that keep this application alive (a viewport
    /// keeps the GUI its window is in), so the application is freed only after this breaks that cycle.
    void shutdown();

private:
    Application app_;
    std::unordered_map<PySystemHandle, PySystem *> systems_;
    PySystemHandle cur_system_id_{0};
};

} // namespace vernon

#endif
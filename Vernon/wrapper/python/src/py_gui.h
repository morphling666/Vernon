#ifndef VERNON_PYTHON_GUI_H
#define VERNON_PYTHON_GUI_H

#include "arch/ui_system/application.h"
#include "py_env.h"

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
using PyPluginHandle = int;
class PySystem;

class PyApplication {
public:
    PyApplication() = default;
    void addGUI(std::string name, int width, int height, PyGUI *gui_wrapper);
    // PyPluginHandle addPlugin(const py::list &deps, py::function create_ui);
    PySystemHandle addSystem(const py::list &deps, float tick);
    void setUpdateCallback(PySystemHandle system, py::function callback);
    void setFixedUpdateCallback(PySystemHandle system, py::function callback);
    void removeSystem(PySystemHandle system);
    // void removePlugin(PySystemHandle plugin);
    void run();
    /// Removes every system. Their Python callbacks may own objects that keep this application alive (a scene keeps
    /// its GUI), so the application is freed only after this breaks that cycle.
    void shutdown();

private:
    Application app_;
    std::unordered_map<PySystemHandle, PySystem *> systems_;
    // std::unordered_map<PyPluginHandle, py::function> create_ui_;
    PySystemHandle cur_system_id_{0};
    // PyPluginHandle cur_plugin_id_{0};
};

} // namespace vernon

#endif
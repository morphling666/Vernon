#ifndef VERNON_PYTHON_GUI_H
#define VERNON_PYTHON_GUI_H

#include "arch/ui_system/application.h"
#include "env.h"

namespace vernon {

class PyGUI {
public:
    PyGUI() = default;
    UIElementHandle buildWindow(std::string name);
    UIElementHandle buildWidget(std::string name);
    UIElementHandle buildText(std::string content);
    void addChild(UIElementHandle parent, UIElementHandle child);
    bool shouldClose() const;
    void update();
    void postUpdate();
    void setGUI(GUI *gui);
    GUI &getGUI();

private:
    GUI *gui_{nullptr};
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

private:
    Application app_;
    std::unordered_map<PySystemHandle, PySystem *> systems_;
    // std::unordered_map<PyPluginHandle, py::function> create_ui_;
    PySystemHandle cur_system_id_{0};
    // PyPluginHandle cur_plugin_id_{0};
};

} // namespace vernon

#endif
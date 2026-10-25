#ifndef VERNON_PYTHON_GUI_H
#define VERNON_PYTHON_GUI_H

#include "api/generated/vernon_api_python.h"
#include "arch/ui_system/application.h"

#include <nanobind/nanobind.h>

#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon {

/// The GUI of a `PyApplication`, which Python views build into.
class PyGUI {
public:
    PyGUI() = default;
    bool shouldClose() const;
    void setGUI(GUI *gui) { gui_ = gui; }
    /// Raises before `PyApplication::addGUI` gave it one.
    GUI &getGUI();

private:
    GUI *gui_{nullptr};
};

using PySystemHandle = int;
class PySystem;

/// What a Python system declares; its components are named as the Engine C API schema names them.
struct PySystemDeclaration {
    std::string name;
    world::Phase phase{world::Phase::Frame};
    /// The step of a fixed system in seconds; none takes the schedule's.
    std::optional<f64> fixed_step;
    std::vector<std::string> reads;
    std::vector<std::string> writes;
    /// The Python events it reads and publishes, by name.
    std::vector<std::string> event_reads;
    std::vector<std::string> publishes;
    bool structural{false};
    std::vector<std::string> sets;
    /// Systems by name, or sets.
    std::vector<std::string> after;
    std::vector<std::string> before;
};

class PyApplication {
public:
    PyApplication() = default;
    void addGUI(std::string name, int width, int height, PyGUI *gui_wrapper, bool vsync);
    /// Adds a system calling `run(time, step, real_time, real_step)` on `world`, none for a system reaching no world.
    /// Raises when its declaration names a component the schema does not, or the schedule refuses it. The API functions
    /// it calls refuse what it does not declare.
    PySystemHandle addSystem(const PySystemDeclaration &declaration, const api::python::World *world,
                             nanobind::callable run);
    /// Replaces what the system calls, keeping its declaration.
    void setRun(PySystemHandle system, nanobind::callable run);
    /// Changes the step of a fixed system, in seconds, from its last step on; raises for another system.
    void setFixedStep(PySystemHandle system, f64 step);
    void removeSystem(PySystemHandle system);
    /// Orders the sets one after another; raises when that closes a cycle.
    void orderSets(std::vector<std::string> sets);
    /// Runs the system or set `target` only while `condition()` returns true; `declaration` gives the components of
    /// `world` it reads, and nothing else. Raises when the schedule refuses it.
    void runIf(std::string target, const PySystemDeclaration &declaration, const api::python::World *world,
               nanobind::callable condition);
    /// Makes the game clock follow the `TimeControl` of `entity`; raises when the entity is not alive.
    void setTimeControl(const api::python::World &world, VernonEngineEntity entity);
    /// One frame; raises when a system fails, naming it.
    void update();
    /// Updates until the GUI closes; raises when a system fails, naming it.
    void run();

    /// Removes every system. Their Python callbacks may own objects that keep this application alive (a view keeps
    /// the GUI it builds into), so the application is freed only after this breaks that cycle.
    void shutdown();

private:
    Application app_;
    std::unordered_map<PySystemHandle, PySystem *> systems_;
    PySystemHandle next_system_{0};
};

} // namespace vernon

#endif
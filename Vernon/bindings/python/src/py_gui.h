#ifndef VERNON_PYTHON_GUI_H
#define VERNON_PYTHON_GUI_H

#include "api/generated/vernon_engine_api.h"
#include "app/ui/application.h"

#include <nanobind/nanobind.h>

#include <optional>
#include <string>
#include <vector>

namespace vernon {

/// The application an Engine API `Application` handle names; raises when it was destroyed.
Application &applicationOf(const VernonEngineApplication &app);

/// The window of an application, which Python views build into. It names the application by its handle, so one kept
/// past the application raises.
class PyGUI {
public:
    explicit PyGUI(VernonEngineApplication app) : app_(app) {}
    bool shouldClose() const;
    /// Raises when the application is gone or opened no window.
    GUI &getGUI() const;

private:
    VernonEngineApplication app_;
};

using PySystemHandle = int;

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

/// Adds a system calling `run(access, time, step, real_time, real_step)` on `world`, none for a system reaching no
/// world, to the application; `access` is the bits of the system's Access for the run, zero on no world. Raises when
/// its declaration names a component the schema does not, or the schedule refuses it. The API functions it calls
/// refuse what it does not declare.
PySystemHandle addPythonSystem(const VernonEngineApplication &app, const PySystemDeclaration &declaration,
                               const VernonEngineWorld *world, nanobind::callable run);
/// Removes a system `addPythonSystem` added; nothing for one removed already.
void removePythonSystem(const VernonEngineApplication &app, PySystemHandle system);
/// Changes the step of a fixed system, in seconds, from its last step on; raises for another system.
void setPythonSystemStep(const VernonEngineApplication &app, PySystemHandle system, f64 step);
/// Orders the sets one after another; raises when that closes a cycle.
void orderSets(const VernonEngineApplication &app, std::vector<std::string> sets);
/// Makes the game clock follow the `TimeControl` of `entity`; raises when the entity is not alive.
void setTimeControl(const VernonEngineApplication &app, const VernonEngineWorld &world, VernonEngineEntity entity);

} // namespace vernon

#endif

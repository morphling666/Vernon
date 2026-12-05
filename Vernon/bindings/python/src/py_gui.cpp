#include "py_gui.h"
#include "py_events.h"
#include "py_world.h"

#include "api/access.h"
#include "api/components.h"
#include "api/generated/vernon_engine_api_impl.h"

#include <mutex>
#include <stdexcept>
#include <unordered_map>

namespace vernon {

Application &applicationOf(const VernonEngineApplication &app) {
    Application *found = api::impl::handles::find(app);
    if (found == nullptr) {
        throw std::runtime_error("app: Application " + std::to_string(app.bits) + " is not alive");
    }
    return *found;
}

bool PyGUI::shouldClose() const { return applicationOf(app_).shouldClose(); }

GUI &PyGUI::getGUI() const {
    GUI *gui = applicationOf(app_).getGUI();
    if (gui == nullptr) {
        throw std::logic_error("the application opened no window");
    }
    return *gui;
}

namespace {

Result<world::SystemDeclaration, std::string> declared(const PySystemDeclaration &python) {
    world::SystemDeclaration declaration;
    declaration.name = python.name;
    declaration.phase = python.phase;
    if (python.fixed_step) {
        declaration.fixed_step = Duration(*python.fixed_step);
    }
    declaration.structural = python.structural;
    declaration.sets = python.sets;
    declaration.after = python.after;
    declaration.before = python.before;
    if (python.structural &&
        !(python.reads.empty() && python.writes.empty() && python.event_reads.empty() && python.publishes.empty())) {
        return Err(python.name + " is structural, so it reaches every component and event and lists none");
    }
    for (const std::string &name : python.event_reads) {
        declaration.reads.push_back(pyEventName(name));
    }
    for (const std::string &name : python.publishes) {
        declaration.publishes.push_back(pyEventName(name));
    }
    if (auto components = api::declareComponents(declaration, python.reads, python.writes); !components) {
        return Err(std::move(components).unwrap_err());
    }
    return Ok(std::move(declaration));
}

world::World *resolved(const VernonEngineWorld *world) { return world != nullptr ? &worldOf(*world) : nullptr; }

/// Runs a Python callable as a system; what it calls through the API is checked against its declaration there.
class PySystem : public world::SystemBase {
public:
    PySystem(world::SystemDeclaration declaration, nanobind::callable run)
        : declaration_(std::move(declaration)), run_(std::move(run)) {}

    // The schedule drops its systems wherever the application is updated or destroyed from, which may be a ctypes
    // call of Host code in Python mode, which releases the GIL; at exit the interpreter may be gone.
    ~PySystem() override {
        if (!Py_IsInitialized()) {
            static_cast<void>(run_.release());
            return;
        }
        const nanobind::gil_scoped_acquire gil;
        run_.reset();
    }

    world::SystemDeclaration declaration() const override { return declaration_; }

private:
    Result<Unit, std::string> execute(world::World *, const world::Clock &clock) override {
        const nanobind::gil_scoped_acquire gil;
        try {
            run_(api::systemAccess().bits, clock.time.count(), clock.step.count(), clock.real_time.count(),
                 clock.real_step.count());
        } catch (const std::exception &error) {
            return Err(std::string(error.what()));
        }
        return Ok(unit);
    }

    world::SystemDeclaration declaration_;
    nanobind::callable run_;
};

/// The Python systems of each application by its handle's bits, which are never reused, so a destroyed application's
/// entries, left behind, are never found: its handle no longer resolves.
struct PythonSystems {
    std::mutex mutex;
    std::unordered_map<u64, std::unordered_map<PySystemHandle, world::SystemBase *>> of;
    PySystemHandle next{0};
};

PythonSystems &pythonSystems() {
    static PythonSystems systems;
    return systems;
}

world::SystemBase &systemOf(const VernonEngineApplication &app, PySystemHandle system) {
    PythonSystems &systems = pythonSystems();
    const std::lock_guard<std::mutex> lock(systems.mutex);
    if (auto added = systems.of.find(app.bits); added != systems.of.end()) {
        if (auto found = added->second.find(system); found != added->second.end()) {
            return *found->second;
        }
    }
    throw std::invalid_argument("no system has the handle " + std::to_string(system));
}

} // namespace

PySystemHandle addPythonSystem(const VernonEngineApplication &app, const PySystemDeclaration &declaration,
                               const VernonEngineWorld *world, nanobind::callable run) {
    Application &application = applicationOf(app);
    world::World *runs_on = resolved(world);
    auto system = declared(declaration);
    if (!system) {
        throw std::invalid_argument(system.unwrap_err());
    }
    auto added =
        application.schedule().add(std::make_unique<PySystem>(std::move(system).unwrap(), std::move(run)), runs_on);
    if (!added) {
        throw std::invalid_argument(added.unwrap_err());
    }
    PythonSystems &systems = pythonSystems();
    const std::lock_guard<std::mutex> lock(systems.mutex);
    systems.of[app.bits][systems.next] = &added.unwrap().get();
    return systems.next++;
}

void removePythonSystem(const VernonEngineApplication &app, PySystemHandle system) {
    Application &application = applicationOf(app);
    PythonSystems &systems = pythonSystems();
    world::SystemBase *removed = nullptr;
    {
        const std::lock_guard<std::mutex> lock(systems.mutex);
        auto added = systems.of.find(app.bits);
        if (added == systems.of.end()) {
            return;
        }
        if (auto found = added->second.find(system); found != added->second.end()) {
            removed = found->second;
            added->second.erase(found);
        }
    }
    // Removing it drops its callable, which may own Python objects, so not under the lock.
    if (removed != nullptr) {
        application.schedule().remove(*removed);
    }
}

void setPythonSystemStep(const VernonEngineApplication &app, PySystemHandle system, f64 step) {
    Application &application = applicationOf(app);
    if (auto changed = application.schedule().setFixedStep(systemOf(app, system), Duration(step)); changed.is_err()) {
        throw std::invalid_argument(changed.unwrap_err());
    }
}

void orderSets(const VernonEngineApplication &app, std::vector<std::string> sets) {
    if (auto ordered = applicationOf(app).schedule().orderSets(std::move(sets)); ordered.is_err()) {
        throw std::invalid_argument(ordered.unwrap_err());
    }
}

void setTimeControl(const VernonEngineApplication &app, const VernonEngineWorld &world, VernonEngineEntity entity) {
    if (auto set = applicationOf(app).schedule().setTimeControl(worldOf(world), api::impl::convert(entity));
        set.is_err()) {
        throw std::invalid_argument(set.unwrap_err());
    }
}

} // namespace vernon

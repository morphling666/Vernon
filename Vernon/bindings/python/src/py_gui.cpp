#include "py_gui.h"
#include "py_events.h"
#include "py_world.h"

#include "api/components.h"
#include "api/generated/vernon_engine_api_impl.h"

#include <algorithm>
#include <stdexcept>

namespace vernon {

bool PyGUI::shouldClose() const { return gui_ != nullptr && gui_->shouldClose(); }

GUI &PyGUI::getGUI() {
    if (gui_ == nullptr) {
        throw std::logic_error("the GUI was not added to an application");
    }
    return *gui_;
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
    for (const std::string &name : python.writes) {
        const auto bound = api::boundComponent(name);
        if (!bound) {
            return Err(python.name + " writes " + name + ", which no component of the API is named");
        }
        if (bound->derived) {
            return Err(python.name + " writes " + name + ", which only the derivation deriving it writes");
        }
        declaration.writes.push_back(bound->type);
        declaration.reads.push_back(bound->type);
    }
    for (const std::string &name : python.reads) {
        const auto bound = api::boundComponent(name);
        if (!bound) {
            return Err(python.name + " reads " + name + ", which no component of the API is named");
        }
        if (std::find(declaration.reads.begin(), declaration.reads.end(), bound->type) != declaration.reads.end()) {
            continue;
        }
        declaration.reads.push_back(bound->type);
        if (bound->derived) {
            declaration.derived.push_back(bound->type);
        }
    }
    return Ok(std::move(declaration));
}

world::World *resolved(const VernonEngineWorld *world) { return world != nullptr ? &worldOf(*world) : nullptr; }

} // namespace

/// Runs a Python callable as a system; what it calls through the API is checked against its declaration there.
class PySystem : public world::SystemBase {
public:
    PySystem(world::SystemDeclaration declaration, nanobind::callable run)
        : declaration_(std::move(declaration)), run_(std::move(run)) {}

    world::SystemDeclaration declaration() const override { return declaration_; }
    void setRun(nanobind::callable run) { run_ = std::move(run); }

private:
    Result<Unit, std::string> execute(world::World *, const world::Clock &clock) override {
        try {
            run_(clock.time.count(), clock.step.count(), clock.real_time.count(), clock.real_step.count());
        } catch (const std::exception &error) {
            return Err(std::string(error.what()));
        }
        return Ok(unit);
    }

    world::SystemDeclaration declaration_;
    nanobind::callable run_;
};

void PyApplication::addGUI(std::string name, int width, int height, PyGUI *gui_wrapper, bool vsync) {
    GUIConfig config;
    config.dock_space = true;
    config.vsync = vsync;
    gui_wrapper->setGUI(&app_.addGUI(std::move(name), width, height, config));
}

PySystemHandle PyApplication::addSystem(const PySystemDeclaration &declaration, const VernonEngineWorld *world,
                                        nanobind::callable run) {
    world::World *runs_on = resolved(world);
    auto system = declared(declaration);
    if (!system) {
        throw std::invalid_argument(system.unwrap_err());
    }
    auto added = app_.schedule().add(std::make_unique<PySystem>(std::move(system).unwrap(), std::move(run)), runs_on);
    if (!added) {
        throw std::invalid_argument(added.unwrap_err());
    }
    systems_[next_system_] = &static_cast<PySystem &>(added.unwrap().get());
    return next_system_++;
}

void PyApplication::setRun(PySystemHandle system, nanobind::callable run) {
    auto iter = systems_.find(system);
    if (iter != systems_.end()) {
        iter->second->setRun(std::move(run));
    }
}

void PyApplication::setFixedStep(PySystemHandle system, f64 step) {
    auto iter = systems_.find(system);
    if (iter == systems_.end()) {
        throw std::invalid_argument("no system has the handle " + std::to_string(system));
    }
    if (auto changed = app_.schedule().setFixedStep(*iter->second, Duration(step)); changed.is_err()) {
        throw std::invalid_argument(changed.unwrap_err());
    }
}

void PyApplication::orderSets(std::vector<std::string> sets) {
    if (auto ordered = app_.schedule().orderSets(std::move(sets)); ordered.is_err()) {
        throw std::invalid_argument(ordered.unwrap_err());
    }
}

void PyApplication::runIf(std::string target, const PySystemDeclaration &declaration, const VernonEngineWorld *world,
                          nanobind::callable condition) {
    world::World *reads_on = resolved(world);
    auto reads = declared(declaration);
    if (!reads) {
        throw std::invalid_argument(reads.unwrap_err());
    }
    auto test = [condition = std::move(condition)](world::World *) -> Result<bool, std::string> {
        try {
            return Ok(nanobind::cast<bool>(condition()));
        } catch (const std::exception &error) {
            return Err(std::string(error.what()));
        }
    };
    if (auto added = app_.schedule().runIf(std::move(target), std::move(reads).unwrap(), reads_on, std::move(test));
        added.is_err()) {
        throw std::invalid_argument(added.unwrap_err());
    }
}

void PyApplication::setTimeControl(const VernonEngineWorld &world, VernonEngineEntity entity) {
    if (auto set = app_.schedule().setTimeControl(worldOf(world), api::impl::convert(entity)); set.is_err()) {
        throw std::invalid_argument(set.unwrap_err());
    }
}

void PyApplication::removeSystem(PySystemHandle system) {
    auto iter = systems_.find(system);
    if (iter != systems_.end()) {
        app_.schedule().remove(*iter->second);
        systems_.erase(iter);
    }
}

void PyApplication::update() {
    if (auto updated = app_.update(); updated.is_err()) {
        throw std::runtime_error(updated.unwrap_err());
    }
}

void PyApplication::run() {
    if (auto ran = app_.run(); ran.is_err()) {
        throw std::runtime_error(ran.unwrap_err());
    }
}

void PyApplication::shutdown() {
    app_.schedule().clear();
    systems_.clear();
}

} // namespace vernon

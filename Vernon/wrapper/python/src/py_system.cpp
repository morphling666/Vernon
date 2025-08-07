#include "py_system.h"

namespace vernon {

class PySystem : public SystemBase {
public:
    PySystem(Duration tick = 20ms) : SystemBase() { tick_interval = tick; }
    void setUpdateCallback(py::function callback) { update_callback_ = std::move(callback); }
    void setFixedUpdateCallback(py::function callback) { fixed_update_callback_ = std::move(callback); }
    void update() override { update_callback_(); }
    void fixedUpdate() override { fixed_update_callback_(); }

private:
    py::function update_callback_;
    py::function fixed_update_callback_;
};

PySystemHandle PySystemGraph::addSystem(const py::list &deps, float tick) {
    systems_[cur_id_] = sys_graph_.addSystem<PySystem>(Duration(tick));
    return cur_id_++;
}

void PySystemGraph::setUpdateCallback(PySystemHandle system, py::function callback) {
    auto iter = systems_.find(system);
    if (iter != systems_.end()) {
        iter->second->setUpdateCallback(std::move(callback));
    }
}

void PySystemGraph::setFixedUpdateCallback(PySystemHandle system, py::function callback) {
    auto iter = systems_.find(system);
    if (iter != systems_.end()) {
        iter->second->setFixedUpdateCallback(std::move(callback));
    }
}

void PySystemGraph::removeSystem(PySystemHandle system) {
    auto iter = systems_.find(system);
    if (iter != systems_.end()) {
        sys_graph_.removeSystem(iter->second);
        systems_.erase(system);
    }
}

void PySystemGraph::run() { sys_graph_.execute(); }

} // namespace vernon
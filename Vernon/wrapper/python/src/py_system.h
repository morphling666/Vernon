#ifndef VERNON_PYTHON_SYSTEM_WRAPPER_H
#define VERNON_PYTHON_SYSTEM_WRAPPER_H

#include "arch/ecs/system.h"
#include "env.h"

namespace vernon {

using PySystemHandle = int;

class PySystem;

class PySystemGraph {
public:
    PySystemGraph() = default;
    PySystemHandle addSystem(const py::list &deps, float tick);
    void setUpdateCallback(PySystemHandle system, py::function callback);
    void setFixedUpdateCallback(PySystemHandle system, py::function callback);
    void removeSystem(PySystemHandle system);
    void run();

private:
    SystemGraph sys_graph_;
    std::unordered_map<PySystemHandle, PySystem *> systems_;
    PySystemHandle cur_id_{0};
};

} // namespace vernon

#endif
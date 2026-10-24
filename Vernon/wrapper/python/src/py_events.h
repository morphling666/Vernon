#ifndef VERNON_PYTHON_EVENTS_H
#define VERNON_PYTHON_EVENTS_H

#include "api/generated/vernon_api_python.h"
#include "utils/types.h"

#include <nanobind/nanobind.h>

#include <string>
#include <vector>

namespace vernon {

/// A Python event as a world keeps it.
struct PyEvent {
    nanobind::object value;
};

/// The name a world keeps the Python events named `name` under, as a Python system declares them.
std::string pyEventName(const std::string &name);

/// Publishes `event` as one of the Python events named `name` on `world`; raises when the running system does not
/// declare publishing them.
void publishEvent(const api::python::World &world, const std::string &name, nanobind::object event);

/// Follows the Python events named `name` on a world, from when it opened. Outliving its world is allowed: it then
/// reads nothing more.
class PyEventCursor {
public:
    PyEventCursor(const api::python::World &world, const std::string &name);
    PyEventCursor(const PyEventCursor &) = delete;
    PyEventCursor &operator=(const PyEventCursor &) = delete;
    ~PyEventCursor();

    /// The events published since the last read, in the order published; raises when the running system does not
    /// declare reading them.
    std::vector<nanobind::object> read();

private:
    u64 world_;
    std::string name_;
    u32 slot_;
};

} // namespace vernon

#endif

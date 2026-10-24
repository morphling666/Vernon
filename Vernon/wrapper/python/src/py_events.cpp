#include "py_events.h"
#include "py_allowed.h"
#include "py_world.h"

#include "api/generated/vernon_api_cpp.h"

namespace vernon {

std::string pyEventName(const std::string &name) { return "events:" + name; }

void publishEvent(const api::python::World &world, const std::string &name, nanobind::object event) {
    world::World &on = worldOf(world);
    const std::string kept = pyEventName(name);
    requireAllowed(world::checkPublish(on, kept));
    on.eventQueue<PyEvent>(kept).push(PyEvent{std::move(event)});
}

PyEventCursor::PyEventCursor(const api::python::World &world, const std::string &name)
    : world_(world.handle().bits), name_(pyEventName(name)),
      slot_(worldOf(world).eventQueue<PyEvent>(name_).openCursor()) {}

PyEventCursor::~PyEventCursor() {
    if (auto found = api::worldTable().find(world_, "world")) {
        found.unwrap().get().eventQueue<PyEvent>(name_).closeCursor(slot_);
    }
}

std::vector<nanobind::object> PyEventCursor::read() {
    auto found = api::worldTable().find(world_, "world");
    if (!found) {
        return {};
    }
    world::World &on = found.unwrap().get();
    requireAllowed(world::checkRead(on, name_));
    std::vector<nanobind::object> events;
    on.eventQueue<PyEvent>(name_).read(slot_, [&](const PyEvent &event) { events.push_back(event.value); });
    return events;
}

} // namespace vernon

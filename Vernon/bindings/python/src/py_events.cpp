#include "py_events.h"
#include "py_allowed.h"
#include "py_world.h"

#include "api/generated/vernon_engine_api_impl.h"

namespace vernon {

std::string pyEventName(const std::string &name) { return "events:" + name; }

void publishEvent(const VernonEngineWorld &world, const std::string &name, nanobind::object event) {
    world::World &on = worldOf(world);
    const std::string kept = pyEventName(name);
    requireAllowed(world::checkPublish(on, kept));
    on.eventQueue<PyEvent>(kept).push(PyEvent{std::move(event)});
}

PyEventCursor::PyEventCursor(const VernonEngineWorld &world, const std::string &name)
    : world_(world.bits), name_(pyEventName(name)), slot_(worldOf(world).eventQueue<PyEvent>(name_).openCursor()) {}

PyEventCursor::~PyEventCursor() {
    if (world::World *found = api::impl::handles::find(VernonEngineWorld{world_})) {
        found->eventQueue<PyEvent>(name_).closeCursor(slot_);
    }
}

std::vector<nanobind::object> PyEventCursor::read() {
    world::World *found = api::impl::handles::find(VernonEngineWorld{world_});
    if (found == nullptr) {
        return {};
    }
    world::World &on = *found;
    requireAllowed(world::checkRead(on, name_));
    std::vector<nanobind::object> events;
    on.eventQueue<PyEvent>(name_).read(slot_, [&](const PyEvent &event) { events.push_back(event.value); });
    return events;
}

} // namespace vernon

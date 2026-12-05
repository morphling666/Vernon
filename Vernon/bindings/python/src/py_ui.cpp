#include "py_ui.h"
#include "py_allowed.h"
#include "py_events.h"
#include "py_world.h"

#include "api/generated/vernon_engine_api_impl.h"

#include <stdexcept>
#include <utility>

namespace vernon {
namespace {

ui::Message pyMessage(const nanobind::object &event) {
    std::string name = pyEventName(nanobind::cast<std::string>(event.type().attr("__qualname__")));
    return ui::Message::publishing(
        [name = std::move(name), event](world::World &world) { world.eventQueue<PyEvent>(name).push(PyEvent{event}); });
}

Option<ui::Message> pyOptionalMessage(const nanobind::object &event) {
    if (event.is_none()) {
        return none;
    }
    return pyMessage(event);
}

} // namespace

PyUi::PyUi(PyGUI &gui, const VernonEngineWorld &world) : ui_(gui.getGUI().host(), worldOf(world)) {}

PyScope PyUi::window(const std::string &title, const ui::WindowOptions &options) {
    return PyScope(ui_.window(title, options));
}

PyScope PyUi::panel(const std::string &key) { return PyScope(ui_.panel(key)); }

PyScope PyUi::tree(const std::string &key, const std::string &label, bool open, bool framed, bool leaf, bool selected,
                   const nanobind::object &clicked) {
    ui::TreeOptions options;
    options.open = open;
    options.framed = framed;
    options.leaf = leaf;
    options.selected = selected;
    options.clicked = pyOptionalMessage(clicked);
    return PyScope(ui_.tree(key, label, options));
}

PyScope PyUi::menuBar() { return PyScope(ui_.menuBar()); }

PyScope PyUi::menu(const std::string &label) { return PyScope(ui_.menu(label)); }

void PyUi::menuItem(const std::string &label, const std::string &shortcut, const nanobind::object &chosen) {
    ui_.menuItem(label, shortcut, pyOptionalMessage(chosen));
}

void PyUi::text(const std::string &content) { ui_.text(content); }

void PyUi::button(const std::string &key, const std::string &label, const nanobind::object &clicked) {
    ui_.button(key, label, pyMessage(clicked));
}

void PyUi::inputFloat3(const std::string &key, const std::string &label, const Eigen::Vector3f &value,
                       nanobind::callable edited) {
    ui_.inputFloat3(key, label, value,
                    [&edited](const Eigen::Vector3f &changed) { return pyMessage(edited(changed)); });
}

std::optional<std::tuple<f32, f32, f32, f32>> PyUi::viewport(const std::string &key,
                                                             const VernonEngineViewport &viewport,
                                                             const std::string &overlay, bool pointer_taken) {
    const SceneViewport *found = api::impl::handles::find(viewport);
    if (found == nullptr) {
        throw std::runtime_error("viewport: Viewport " + std::to_string(viewport.bits) + " is not alive");
    }
    ui::ViewportOptions options;
    options.overlay = overlay;
    options.pointer_taken = pointer_taken;
    const Option<geometry::AxisAlignedBound2f> rect = ui_.viewport(key, found->display(), options);
    if (!rect) {
        return std::nullopt;
    }
    return std::tuple{rect->minVertex().x(), rect->minVertex().y(), rect->maxVertex().x(), rect->maxVertex().y()};
}

void PyUi::image(const std::string &asset, const Eigen::Vector2f &min, const Eigen::Vector2f &max) {
    ui_.image(asset, min, max);
}

void PyUi::fill(const Eigen::Vector4f &color) { ui_.fill(color); }

void PyUi::sameLine() { ui_.sameLine(); }

PyViewportInputCursor::PyViewportInputCursor(const VernonEngineWorld &world)
    : world_(world.bits),
      slot_(worldOf(world).eventQueue<ui::ViewportInput>(world::eventName<ui::ViewportInput>()).openCursor()) {}

PyViewportInputCursor::~PyViewportInputCursor() {
    if (world::World *found = api::impl::handles::find(VernonEngineWorld{world_})) {
        found->eventQueue<ui::ViewportInput>(world::eventName<ui::ViewportInput>()).closeCursor(slot_);
    }
}

std::vector<ui::ViewportInput> PyViewportInputCursor::read() {
    world::World *found = api::impl::handles::find(VernonEngineWorld{world_});
    if (found == nullptr) {
        return {};
    }
    world::World &on = *found;
    const std::string name = world::eventName<ui::ViewportInput>();
    requireAllowed(world::checkRead(on, name));
    std::vector<ui::ViewportInput> inputs;
    on.eventQueue<ui::ViewportInput>(name).read(slot_,
                                                [&](const ui::ViewportInput &input) { inputs.push_back(input); });
    return inputs;
}

} // namespace vernon

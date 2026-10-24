#ifndef VERNON_PYTHON_UI_H
#define VERNON_PYTHON_UI_H

#include "api/generated/vernon_api_python.h"
#include "arch/ui_system/ui.h"
#include "py_gui.h"

#include <nanobind/nanobind.h>

#include <optional>
#include <string>
#include <tuple>
#include <vector>

namespace vernon {

/// A container a `PyUi` opened, as a context manager: entering gives whether its contents show, and exiting closes
/// it.
class PyScope {
public:
    explicit PyScope(ui::Ui::Scope scope) : shown_(static_cast<bool>(scope)), scope_(std::move(scope)) {}

    bool enter() const { return shown_; }
    void exit() { scope_.reset(); }

private:
    bool shown_;
    std::optional<ui::Ui::Scope> scope_;
};

/// A Python view's builder over its GUI's host and its world. An element's message is a Python event, published
/// under its class's `__qualname__` as Python systems read events; an element whose message is None is disabled.
class PyUi {
public:
    PyUi(PyGUI &gui, const api::python::World &world);

    PyScope window(const std::string &title, const ui::WindowOptions &options);
    PyScope panel(const std::string &key);
    PyScope tree(const std::string &key, const std::string &label, bool open, bool framed, bool leaf, bool selected,
                 const nanobind::object &clicked);
    PyScope menuBar();
    PyScope menu(const std::string &label);

    void menuItem(const std::string &label, const std::string &shortcut, const nanobind::object &chosen);
    void text(const std::string &content);
    void button(const std::string &key, const std::string &label, const nanobind::object &clicked);
    /// `edited(value)` makes the event from the edited value, three floats.
    void inputFloat3(const std::string &key, const std::string &label, const Eigen::Vector3f &value,
                     nanobind::callable edited);
    /// The viewport's display; see `ui::Ui::viewport`. Returns the screen rectangle it fills as (left, top, right,
    /// bottom); none while hidden. Raises when the viewport was destroyed.
    std::optional<std::tuple<f32, f32, f32, f32>> viewport(const std::string &key,
                                                           const api::python::Viewport &viewport,
                                                           const std::string &overlay, bool pointer_taken);
    void image(const std::string &asset, const Eigen::Vector2f &min, const Eigen::Vector2f &max);
    void fill(const Eigen::Vector4f &color);
    void sameLine();
    f64 fps() const { return ui_.fps(); }

private:
    ui::Ui ui_;
};

/// Follows the `ui::ViewportInput`s of a world, from when it opened, as `PyEventCursor` follows Python events.
class PyViewportInputCursor {
public:
    explicit PyViewportInputCursor(const api::python::World &world);
    PyViewportInputCursor(const PyViewportInputCursor &) = delete;
    PyViewportInputCursor &operator=(const PyViewportInputCursor &) = delete;
    ~PyViewportInputCursor();

    /// Raises when the running system does not declare reading them.
    std::vector<ui::ViewportInput> read();

private:
    u64 world_;
    u32 slot_;
};

} // namespace vernon

#endif

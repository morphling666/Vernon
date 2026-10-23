#include "py_viewport_window.h"

#include "api/generated/vernon_api_cpp.h"
#include "utils/format.hpp"

namespace vernon {

PyViewportWindow::PyViewportWindow(std::string name, PyGUI *py_gui, const api::python::Viewport &viewport) {
    GUI &gui = py_gui->getGUI();
    Window *window = gui.buildElement<Window>(name);
    window->hideTabBar() = true;
    element_ = window;
    // The window outlives this object and the viewport, so it finds the viewport by handle each time.
    const u64 handle = viewport.handle().bits;
    window->subscribe<ResizeEvent>([handle, &gui](const ResizeEvent &event) {
        auto found = api::viewportTable().find(handle, "viewport");
        if (!found) {
            return;
        }
        const Eigen::Vector2f resolution = event.new_size.cwiseProduct(gui.dpi()).cwiseMax(1.0F);
        auto resized =
            found.unwrap().get().resize({static_cast<u32>(resolution.x()), static_cast<u32>(resolution.y())});
        if (!resized) {
            VERNON_PANIC("Failed to resize the viewport of a Python window: {}", resized.unwrap_err());
        }
    });
    window->visual().addVisualCallback([handle, &gui](const Painter &painter) {
        auto found = api::viewportTable().find(handle, "viewport");
        if (!found) {
            return;
        }
        painter.fillRectImage(Rectangle(), found.unwrap().get().display());
        Rectangle text_rect(Eigen::Vector2f(90_pct, 2_pct), Eigen::Vector2f(100_pct, 8_pct));
        painter.fillRectText(text_rect, utils::format("fps: {}", gui.fps()));
    });
    py_gui->getDockSpace().dockWindow(name);
}

} // namespace vernon

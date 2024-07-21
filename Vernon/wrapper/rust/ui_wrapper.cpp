#include "ui_wrapper.h"
#include "ui_element_wrapper.h"

#include "arch/ui_system/application.h"
#include "common.h"

#include <algorithm>
#include <functional>
#include <set>
#include <string>
#include <unordered_map>

namespace Vernon {

// Toy implementation of an in-memory blobstore.
//
// In reality the implementation of BlobstoreClient could be a large complex C++
// library.

class ApplicationWrapper::AppImpl {
public:
    AppImpl(const std::string &name) : app(name, 1280, 680) {}
    Application app;
};

ApplicationWrapper::ApplicationWrapper(const std::string &name)
    : _impl(std::make_shared<ApplicationWrapper::AppImpl>(name)) {}

void ApplicationWrapper::add_ui_system(const App &app, rust::Fn<void(const App &)> ui_loader) const {
    _impl->app.addUILoader([ui_loader, &app]() { ui_loader(app); });
}

void ApplicationWrapper::reload_toggle() const { _impl->app.reloadToggle(); }

std::int32_t ApplicationWrapper::build_window(const std::unique_ptr<UIElementWrapper> &window, int dock_id) const {
    if (auto win = std::dynamic_pointer_cast<Window>(window->get_element()))
        return _impl->app.buildWindow(win, dock_id);
    return -1;
}

std::int32_t ApplicationWrapper::build_dock_space() const { return _impl->app.buildDockSpace(); }

void ApplicationWrapper::close(std::int32_t handle) const {
    if (auto elem = _impl->app.getElement<UIElement>(handle)) {
        elem->close();
    }
}

void ApplicationWrapper::run() const { _impl->app.run(); }

std::unique_ptr<ApplicationWrapper> new_application(rust::Str name) {
    return std::make_unique<ApplicationWrapper>(rustStr2stdString(name));
}
} // namespace Vernon
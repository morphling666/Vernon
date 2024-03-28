#include "ui_wrapper.h"
// #include "vernon/src/main.rs.h"
#include "arch/ui_system/application.h"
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
std::string rustStr2stdString(const rust::Str &str) {
    std::string std_string;
    for (auto it = str.begin(); it != str.end(); ++it) {
        std_string.push_back(*it);
    }
    return std_string;
}

class ApplicationWrapper::impl {
public:
    impl(const std::string &name) : app(name, 1280, 680) {}
    Application app;
};

ApplicationWrapper::ApplicationWrapper(const std::string &name) : _impl(new ApplicationWrapper::impl{name}) {}
std::int32_t ApplicationWrapper::build_window(rust::Str name) const {
    return _impl->app.buildWindow(std::make_shared<Window>(rustStr2stdString(name)));
}

void ApplicationWrapper::load_image(std::int32_t handle, rust::Str name) const {
    _impl->app.getElement<Window>(handle)->loadImage(rustStr2stdString(name));
}

std::int32_t ApplicationWrapper::build_button(std::int32_t parent_handle, rust::Str name) const {
    return _impl->app.getElement<Window>(parent_handle)
        ->buildChildElement(std::make_shared<Button>(rustStr2stdString(name)));
}

void ApplicationWrapper::button_onclick(std::int32_t handle, rust::Fn<void()> callback) const {
    _impl->app.getElement<Button>(handle)->addEventHandler<MouseEvent>([callback](const MouseEvent &event) {
        if (event.buttons() == LeftButton)
            callback();
    });
}

void ApplicationWrapper::run() const { _impl->app.run(); }

std::unique_ptr<ApplicationWrapper> new_application(rust::Str name) {
    return std::make_unique<ApplicationWrapper>(rustStr2stdString(name));
}
} // namespace Vernon
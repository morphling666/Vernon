#include "ui_element_wrapper.h"
#include "arch/ui_system/button.h"
#include "arch/ui_system/window.h"
#include "bound_wrapper.h"
#include "common.h"
#include "test_ui/src/ui_element/ui_element.rs.h"

namespace Vernon {

class UIElementWrapper::UIElementImpl {
public:
    UIElementImpl() {}
    std::shared_ptr<UIElement> element;
};

UIElementWrapper::UIElementWrapper() : _impl(std::make_unique<UIElementWrapper::UIElementImpl>()) {}

std::int32_t UIElementWrapper::build_child_element(const std::shared_ptr<UIElementWrapper> &elem) const {
    if (auto window = std::dynamic_pointer_cast<Window>(_impl->element)) {
        return window->buildChildElement(elem->cast());
    }
    return -1;
}

void UIElementWrapper::new_window(rust::Str name) const {
    _impl->element = std::make_shared<Window>(rustStr2stdString(name));
}

void UIElementWrapper::new_button(rust::Str name) const {
    _impl->element = std::make_shared<Button>(rustStr2stdString(name));
}

void UIElementWrapper::add_mouse_event_handler(rust::Fn<void(const SharedMouseEvent &event)> handler) const {
    _impl->element->addEventHandler<MouseEvent>([handler](const MouseEvent &event) {
        SharedMouseEvent se{event.position().x(), event.position().y()};
        handler(se);
    });
}

void UIElementWrapper::paint_image(rust::Str img_path, const std::unique_ptr<BoundWrapper> &bound, int z_index) const {
    if (auto aabb = bound->cast<Geometry::BoundBox2f>()) {
        if (auto item = std::dynamic_pointer_cast<Button>(_impl->element)) {
            return item->addImage(rustStr2stdString(img_path), aabb->minVertex(), aabb->maxVertex(), z_index);
        }
    }
}

std::shared_ptr<UIElement> UIElementWrapper::cast() { return _impl->element; }

std::shared_ptr<UIElementWrapper> new_element() { return std::make_shared<UIElementWrapper>(); }

} // namespace Vernon
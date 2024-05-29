#include "ui_element_wrapper.h"
#include "arch/ui_system/button.h"
#include "arch/ui_system/window.h"
#include "bound_wrapper.h"
#include "common.h"
#include "vernon/src/ui_system/ui_element.rs.h"

namespace Vernon {

class UIElementWrapper::UIElementImpl {
public:
    UIElementImpl() {}
    std::shared_ptr<UIElement> element;
};

UIElementWrapper::UIElementWrapper() : _impl(std::make_shared<UIElementWrapper::UIElementImpl>()) {}

std::int32_t UIElementWrapper::build_child_element(const std::unique_ptr<UIElementWrapper> &elem) const {
    if (auto window = std::dynamic_pointer_cast<Window>(_impl->element)) {
        return window->buildChildElement(elem->get_element());
    }
    return -1;
}

void UIElementWrapper::new_window(rust::Str name) const {
    _impl->element = std::make_shared<Window>(rustStr2stdString(name));
}

void UIElementWrapper::new_button(rust::Str name) const {
    _impl->element = std::make_shared<Button>(rustStr2stdString(name));
}

void UIElementWrapper::close() const { _impl->element->close(); }

void UIElementWrapper::close_children() const {
    if (auto window = std::dynamic_pointer_cast<Window>(_impl->element)) {
        window->closeChildren();
    }
}

void UIElementWrapper::add_mouse_event_handler(char *obj,
                                               rust::Fn<void(char *, const SharedMouseEvent &event)> handler) const {
    _impl->element->addMouseEventHandler([obj, handler](const MouseEvent &event) {
        handler(obj, SharedMouseEvent{event.modifiers(), event.buttons(), event.action(), event.position().x(),
                                      event.position().y()});
    });
}

void UIElementWrapper::add_keyboard_event_handler(
    char *obj, rust::Fn<void(char *, const SharedKeyBoardEvent &event)> handler) const {
    _impl->element->addKeyboardEventHandler([obj, handler](const KeyboardEvent &event) {
        handler(obj, SharedKeyBoardEvent{event.modifiers(), event.key(), event.action()});
    });
}

void UIElementWrapper::add_wheel_event_handler(char *obj,
                                               rust::Fn<void(char *, const SharedWheelEvent &event)> handler) const {
    _impl->element->addWheelEventHandler([obj, handler](const WheelEvent &event) {
        handler(obj, SharedWheelEvent{event.offset().x(), event.offset().y()});
    });
}

void UIElementWrapper::appy_style_sheet(const SharedStyleSheet &style_sheet) const {
    _impl->element->styleSheet().position = Eigen::Vector2f(style_sheet.position);
    _impl->element->styleSheet().size = Eigen::Vector2f(style_sheet.size);
    _impl->element->styleSheet().size_policy = static_cast<SizePolicy>(style_sheet.size_policy);
    _impl->element->styleSheet().visible = style_sheet.visible;
    _impl->element->styleSheet().border_width = style_sheet.border_width;
}

void UIElementWrapper::paint_image(rust::Str img_path, const std::unique_ptr<BoundWrapper> &bound, int z_index) const {
    if (auto aabb = bound->cast<Geometry::BoundBox2f>()) {
        if (auto item = std::dynamic_pointer_cast<Button>(_impl->element)) {
            return item->addImage(rustStr2stdString(img_path), aabb->minVertex(), aabb->maxVertex(), z_index);
        }
    }
}

std::shared_ptr<UIElement> UIElementWrapper::get_element() { return _impl->element; }

std::unique_ptr<UIElementWrapper> new_element() { return std::make_unique<UIElementWrapper>(); }

} // namespace Vernon
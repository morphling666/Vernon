#pragma once
#ifndef RUST_UI_ELEMENT_WRAPPER_H
#define RUST_UI_ELEMENT_WRAPPER_H

#include "rust/cxx.h"
#include <memory>

namespace Vernon {

struct SharedMouseEvent;
struct SharedMouseEventHandler;
struct SharedStyleSheet;

class UIElement;
class BoundWrapper;

class UIElementWrapper {
public:
    class UIElementImpl;
    UIElementWrapper();
    void new_window(rust::Str name) const;
    void new_button(rust::Str name) const;
    void appy_style_sheet(const SharedStyleSheet &style_sheet) const;
    std::int32_t build_child_element(const std::shared_ptr<UIElementWrapper> &elem) const;
    void add_mouse_event_handler(rust::Fn<void(const SharedMouseEvent &event)> handler) const;
    void paint_image(rust::Str img_path, const std::unique_ptr<BoundWrapper> &bound, int z_index) const;
    std::shared_ptr<UIElement> cast();

private:
    std::unique_ptr<UIElementImpl> _impl;
};

std::shared_ptr<UIElementWrapper> new_element();

} // namespace Vernon

#endif
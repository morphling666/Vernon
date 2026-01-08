#include "application.h"
#include "imgui.h"
#include "logger/logger.h"

namespace vernon {

void MouseDragEvent::sendPayload(const std::string &name, void *data, size_t size) const {
    ImGui::SetDragDropPayload(name.c_str(), data, size);
}

void *MouseDropEvent::recievePayload(const std::string &name) const {
    if (const ImGuiPayload *payload = ImGui::AcceptDragDropPayload(name.c_str())) {
        return payload->Data;
    }
    return nullptr;
}

UIElement::UIElement() : size_(0, 0), global_pos_(0, 0), local_pos_(0, 0) {
    addEventHandler<PaintEvent>([this](const PaintEvent &event) { visual_.paint(Painter(event.element)); });
}

int UIElement::width() const { return (int)size_.x(); }

int UIElement::height() const { return (int)size_.y(); }

void UIElement::pushStyleSheet() {
    UIElement *pelem = gui_->parent(handle_);
    // UIElement *pelem = top_application->parent(_handle);
    local_pos_.x() = ImGui::GetCursorPos().x;
    local_pos_.y() = ImGui::GetCursorPos().y;
    // no parent, skip directly
    if (!pelem) {
        return;
    }
    switch (style_sheet_.size_policy) {
    case SizePolicy::Relative:
        // position and size should be 0~1 which represents percentage of parent window
        if (style_sheet_.position.has_value()) {
            local_pos_ = style_sheet_.position.value().cwiseProduct(pelem->size());
            global_pos_ = pelem->globalPosition() + local_pos_;
        }
        if (style_sheet_.size.has_value()) {
            size_ = style_sheet_.size.value().cwiseProduct(pelem->size());
        }
        break;
    case SizePolicy::Fixed:
        // position and size should be true width and height
        if (style_sheet_.position.has_value()) {
            local_pos_ = style_sheet_.position.value();
            global_pos_ = pelem->globalPosition() + local_pos_;
        }
        if (style_sheet_.size.has_value()) {
            size_ = style_sheet_.size.value();
        }
        break;
    case SizePolicy::Expand:
        local_pos_.setZero();
        global_pos_ = pelem->globalPosition();
        size_ = pelem->size();
    default:
        break;
    }
}

void UIElement::setStyleSheet(const StyleSheet &style_sheet) { style_sheet_ = style_sheet; }

VisualEffect &UIElement::visual() { return visual_; }

void UIElement::addChild(UIElement *child) {
    if (gui_) {
        gui_->addChild(this, child);
    }
}

void UIElement::updateElementPos() {
    global_pos_.x() = ImGui::GetItemRectMin().x;
    global_pos_.y() = ImGui::GetItemRectMin().y;
    if (gui_) {
        if (UIElement *pelem = gui_->parent(handle_)) {
            local_pos_ = global_pos_ - pelem->globalPosition();
            return;
        }
    }
    local_pos_ = global_pos_;
}

void UIElement::updateElementSize() {
    Eigen::Vector2f old_size = size_;
    size_.x() = ImGui::GetItemRectSize().x;
    size_.y() = ImGui::GetItemRectSize().y;
    if ((old_size - size_).norm() > 1e-2) {
        emit<ResizeEvent>(ResizeEvent{old_size, size_});
    }
}

void UIElement::addMouseEventHandler(std::function<void(const MouseEvent &)> handler) {
    addEventHandler<MouseEvent>(handler);
}

void UIElement::addKeyboardEventHandler(std::function<void(const KeyboardEvent &)> handler) {
    addEventHandler<KeyboardEvent>(handler);
}

void UIElement::addWheelEventHandler(std::function<void(const WheelEvent &)> handler) {
    addEventHandler<WheelEvent>(handler);
}

void UIElement::closeChildren() {
    if (gui_) {
        for (auto &child : gui_->chilren(handle_))
            gui_->pushClosedElement(child->handle());
    }
}

void UIElement::close() {
    if (gui_) {
        gui_->pushClosedElement(handle_);
    }
    visual_.clear();
}

UIElement::~UIElement() { utils::println("element dtor: {}", handle_); }

} // namespace vernon
#include "button.h"
#include "device_input.h"
#include "imgui.h"
#include "logger/logger.h"

namespace vernon {

Button::Button() : UIElement(), _label("") {}

Button::Button(const std::string &label) : UIElement(), _label(label) {}

void Button::pushStyleSheet() {
    UIElement::pushStyleSheet();
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.f, 0.f, 0.f, 0.f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.f, 0.f, 0.f, 0.f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.f, 0.f, 0.f, 0.f));
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, style_sheet_.rounding);
    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, style_sheet_.border_width);
    ImGui::SetCursorPos(ImVec2(local_pos_.x(), local_pos_.y()));
}

void Button::popStyleSheet() {
    ImGui::PopStyleVar(2);
    ImGui::PopStyleColor(3);
}

void Button::begin() {
    // emit events and trigger handler
    if (ImGui::Button(_label.c_str(), ImVec2(size_.x(), size_.y()))) {
        emit<MouseEvent>(MouseEvent(NoModifier, LeftButton, MousePress,
                                    Eigen::Vector2f(ImGui::GetMousePos().x, ImGui::GetMousePos().y)));
    }
    if (ImGui::IsItemHovered()) {
        // std::cout <<"emit button elem="<<this<<std::endl;
        emit<MouseEvent>(MouseEvent(NoModifier, NoButton, MouseMove,
                                    Eigen::Vector2f(ImGui::GetMousePos().x, ImGui::GetMousePos().y)));
    }
    updateElementPos();
    updateElementSize();

    // handle drag event
    if (ImGui::BeginDragDropSource()) {
        emit<MouseDragEvent>(MouseDragEvent{});
        ImGui::Text("button %d", handle_);
        ImGui::EndDragDropSource();
    }
    // handle drop event
    if (ImGui::BeginDragDropTarget()) {
        emit<MouseDropEvent>(MouseDropEvent{});
        ImGui::EndDragDropTarget();
    }
    // handle paint event
    emit<PaintEvent>(PaintEvent{this});
}

} // namespace vernon
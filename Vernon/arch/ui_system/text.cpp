#include "text.h"
#include "imgui.h"
#include "logger/logger.h"
namespace vernon {

Text::Text(std::string content) : content_(std::move(content)) {}

void Text::pushStyleSheet() {
    UIElement::pushStyleSheet();
    ImGui::SetCursorPos(ImVec2(local_pos_.x(), local_pos_.y()));
}

bool Text::begin() {
    // ImGui::SetWindowFontScale(1.7);
    // float cos_a = ImCos(1.0);
    // float sin_a = ImSin(1.0);
    // int vtx_idx_begin = ImGui::GetWindowDrawList()->_VtxCurrentIdx;
    ImGui::Text("%s", content_.c_str());
    int vtx_idx_end = ImGui::GetWindowDrawList()->_VtxCurrentIdx;
    updateElementPos();
    updateElementSize();
    // ImVec2 center = ImVec2(global_pos.x() + _size.x() / 2, global_pos.y() + _size.y() / 2);
    // ImGui::ShadeVertsTransformPos(ImGui::GetWindowDrawList(), vtx_idx_begin, vtx_idx_end, center, cos_a, sin_a,
    // center); ImGui::SetWindowFontScale(1.0); std::cout<<"window:"<<_name<<",size="<<size<<std::endl;
    return true;
}

InputText::InputText(std::string label) : label_(std::move(label)) {}

void InputText::pushStyleSheet() {
    UIElement::pushStyleSheet();
    ImGui::SetCursorPos(ImVec2(local_pos_.x(), local_pos_.y()));
}

bool InputText::begin() {
    static char content[] = "hello text";
    ImGui::InputText(label_.c_str(), content, IM_ARRAYSIZE(content));
    updateElementPos();
    updateElementSize();
    return true;
}

} // namespace vernon
#include "text.h"
#include "imgui.h"
#include "logger/logger.h"
namespace Vernon {

Text::Text(const std::string &content) : UIElement(), _content(content) {}

void Text::begin() {
    UIElement::applyStyleSheet();
    if (!isInit())
        return;
    ImGui::SetCursorPos(ImVec2(local_pos.x(), local_pos.y()));
    // ImGui::SetWindowFontScale(1.7);
    // float cos_a = ImCos(1.0);
    // float sin_a = ImSin(1.0);
    // int vtx_idx_begin = ImGui::GetWindowDrawList()->_VtxCurrentIdx;
    ImGui::Text("%s", _content.c_str());
    int vtx_idx_end = ImGui::GetWindowDrawList()->_VtxCurrentIdx;
    updateElementPos();
    updateElementSize();
    // ImVec2 center = ImVec2(global_pos.x() + _size.x() / 2, global_pos.y() + _size.y() / 2);
    // ImGui::ShadeVertsTransformPos(ImGui::GetWindowDrawList(), vtx_idx_begin, vtx_idx_end, center, cos_a, sin_a,
    // center); ImGui::SetWindowFontScale(1.0); std::cout<<"window:"<<_name<<",size="<<size<<std::endl;
}

} // namespace Vernon
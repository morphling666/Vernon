#include "button.h"
#include "device_input.h"
#include "imgui.h"
#include "logger/logger.h"

namespace Vernon {

Button::Button(const std::string &label) : UIElement(), _label(label) { applyDefaultEventHandler(); }

void Button::applyDefaultEventHandler() {
    addEventHandler<PaintEvent>([this](const PaintEvent &event) { image_layer.paint(); });
}

void Button::applyStyleSheet() {
    UIElement::applyStyleSheet();
    if (!isInit())
        return;
    // local_pos = local_pos + (_size - _size.cwiseProduct(style_sheet.scale)) / 2;
    ImGui::SetCursorPos(ImVec2(local_pos.x(), local_pos.y()));
    // Utils::println("size={},pos={}", _size, local_pos);
}

void Button::begin() {
    // emit events and trigger handler
    // ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.f, 0.f, 0.f, 0.f));
    // ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.f, 0.f, 0.f, 0.f));
    // ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.f, 0.f, 0.f, 0.f));
    applyStyleSheet();
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, style_sheet.rounded_param.radius);
    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, style_sheet.border_width);
    if (ImGui::Button(_label.c_str(), ImVec2(_size.x(), _size.y()))) {
        emit<MouseEvent>(MouseEvent(NoModifier, LeftButton, MousePress,
                                    Eigen::Vector2f(ImGui::GetMousePos().x, ImGui::GetMousePos().y)));
    }
    if (ImGui::IsItemHovered()) {
        emit<MouseEvent>(MouseEvent(NoModifier, NoButton, MouseMove,
                                    Eigen::Vector2f(ImGui::GetMousePos().x, ImGui::GetMousePos().y)));
    }
    updateElementPos();
    updateElementSize();
    for (auto &rect : layer_rect) {
        image_layer.updateLayerRectangle(rect.first, calcImageLayerRectangle(rect.second));
    }

    // handle drag event
    if (ImGui::BeginDragDropSource()) {
        emit<MouseDragEvent>(MouseDragEvent{});
        ImGui::Text("button %d", _handle);
        ImGui::EndDragDropSource();
    }
    // handle drop event
    if (ImGui::BeginDragDropTarget()) {
        emit<MouseDropEvent>(MouseDropEvent{});
        ImGui::EndDragDropTarget();
    }
    // handle paint event
    emit<PaintEvent>(PaintEvent{this});

    ImGui::PopStyleVar(2);
    // ImGui::PopStyleColor(3);
}

Rectangle Button::calcImageLayerRectangle(const Rectangle &rel_rect) {
    Rectangle rect(global_pos, global_pos + _size);
    Eigen::Vector2f rel_size = rel_rect.maxVertex() - rel_rect.minVertex();
    switch (style_sheet.size_policy) {
    case SizePolicy::Relative: {
        Eigen::Vector2f min_vertex = global_pos + rel_rect.minVertex().cwiseProduct(_size);
        Eigen::Vector2f max_vertex = min_vertex + rel_size.cwiseProduct(_size);
        rect.buildBox(min_vertex, max_vertex);
        break;
    }
    case SizePolicy::Fixed: {
        Eigen::Vector2f min_vertex = global_pos + rel_rect.minVertex();
        Eigen::Vector2f max_vertex = min_vertex + rel_size;
        rect.buildBox(min_vertex, max_vertex);
        break;
    }
    case SizePolicy::Expand: {
        Eigen::Vector2f min_vertex = global_pos;
        Eigen::Vector2f max_vertex = min_vertex + _size;
        rect.buildBox(min_vertex, max_vertex);
        break;
    }
    default:
        break;
    }
    return rect;
}

void Button::addColor(const Color &color, const Eigen::Vector2f &min_pos, const Eigen::Vector2f &size_hint,
                      int z_index) {
    Rectangle rect(min_pos, min_pos + size_hint);
    int layer_id = image_layer.addLayer(color, rect, z_index);
    layer_rect[layer_id] = rect;
}

void Button::addImage(const std::string &img, const Eigen::Vector2f &min_pos, const Eigen::Vector2f &size_hint,
                      int z_index) {
    Render::Texture2D texture;
    texture.createTexture(img, GL_RGBA, GL_UNSIGNED_BYTE);
    addTexture(texture, min_pos, size_hint, z_index);
    Utils::println("add image end");
}

void Button::addTexture(const Render::Texture2D &texture, const Eigen::Vector2f &min_pos,
                        const Eigen::Vector2f &size_hint, int z_index) {
    Rectangle rect(min_pos, min_pos + size_hint);
    int layer_id = image_layer.addLayer(texture, rect, z_index);
    layer_rect[layer_id] = rect;
    Utils::println("add texture end");
}

void Button::addText(const std::string &text, const Eigen::Vector2f &min_pos, const Eigen::Vector2f &size_hint,
                     int z_index) {
    Rectangle rect(min_pos, min_pos + size_hint);
    int layer_id = image_layer.addLayer(text, rect, z_index);
    layer_rect[layer_id] = rect;
}

} // namespace Vernon
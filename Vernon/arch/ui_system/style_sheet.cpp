#include "style_sheet.h"
#include "imgui.h"
#include "imgui_internal.h"
#include "logger/logger.h"

namespace Vernon {

template <typename T> ImVec2 EigenVector2ToImVec2(const Eigen::Vector2<T> &v) { return ImVec2(v.x(), v.y()); }

template <typename T> Eigen::Vector2<T> ImVec2ToEigenVector2(const ImVec2 &v) { return Eigen::Vector2<T>(v.x, v.y); }

int ImageLayer::addLayer(const Color &color, const Rectangle &rect, int z_index) {
    layers.emplace_back(LayerProperty(color, rect));
    layer_depth.emplace_back(std::pair<int, int>{layer_depth.size(), z_index});
    std::stable_sort(
        layer_depth.begin(), layer_depth.end(),
        [](const std::pair<int, int> &left, const std::pair<int, int> &right) { return left.second < right.second; });
    return layers.size() - 1;
}

int ImageLayer::addLayer(const Render::Texture2D &texture, const Rectangle &rect, int z_index) {
    layers.emplace_back(LayerProperty(texture, rect));
    layer_depth.emplace_back(std::pair<int, int>{layer_depth.size(), z_index});
    std::stable_sort(
        layer_depth.begin(), layer_depth.end(),
        [](const std::pair<int, int> &left, const std::pair<int, int> &right) { return left.second < right.second; });
    return layers.size() - 1;
}

int ImageLayer::addLayer(const std::string &text, const Rectangle &rect, int z_index) {
    layers.emplace_back(LayerProperty(text, rect));
    layer_depth.emplace_back(std::pair<int, int>{layer_depth.size(), z_index});
    std::stable_sort(
        layer_depth.begin(), layer_depth.end(),
        [](const std::pair<int, int> &left, const std::pair<int, int> &right) { return left.second < right.second; });
    return layers.size() - 1;
}

void ImageLayer::updateLayerDepth(int layer_id, int z_index) {}

void ImageLayer::updateLayerRectangle(int layer_id, const Rectangle &rect) { layers[layer_id].second = rect; }

void ImageLayer::updateLayerImage(int layer_id, const Color &color) {
    if (std::holds_alternative<Color>(layers[layer_id].first)) {
        layers[layer_id].first = color;
    }
}

void ImageLayer::updateLayerImage(int layer_id, const Render::Texture2D &texture) {
    if (std::holds_alternative<Render::Texture2D>(layers[layer_id].first)) {
        layers[layer_id].first = texture;
    }
}

void ImageLayer::updateLayerImage(int layer_id, const std::string &text) {
    if (std::holds_alternative<std::string>(layers[layer_id].first)) {
        layers[layer_id].first = text;
    }
}

void ImageLayer::paint() {
    Painter painter;
    for (auto &depth : layer_depth) {
        int index = depth.first;
        if (std::holds_alternative<Color>(layers[index].first)) {
            painter.fillRectColor(layers[index].second, std::get<Color>(layers[index].first));
        }
        if (std::holds_alternative<Render::Texture2D>(layers[index].first)) {
            painter.fillRectImage(layers[index].second, std::get<Render::Texture2D>(layers[index].first));
        }
        if (std::holds_alternative<std::string>(layers[index].first)) {
            // ImGui::PushStyleColor(ImGuiCol_Text, IM_COL32(0,0,0,255));
            painter.fillRectText(layers[index].second, std::get<std::string>(layers[index].first));
            // ImGui::PopStyleColor();
        }
    }
}

RoundedParam::RoundedParam() : radius(0), corner_flags(ImDrawFlags_RoundCornersAll) {}

Painter::Painter() {}

void Painter::fillRectColor(const Rectangle &rect, const Color &color) {
    ImGui::GetWindowDrawList()->AddRectFilled(EigenVector2ToImVec2(rect.minVertex()),
                                              EigenVector2ToImVec2(rect.maxVertex()),
                                              IM_COL32(color.x(), color.y(), color.z(), color.w()));
}

void Painter::fillRectMultiColor(const Rectangle &rect, const Color &up_left, const Color &up_right,
                                 const Color &bot_right, const Color &bot_left) {
    ImGui::GetWindowDrawList()->AddRectFilledMultiColor(
        EigenVector2ToImVec2(rect.minVertex()), EigenVector2ToImVec2(rect.maxVertex()),
        IM_COL32(up_left.x(), up_left.y(), up_left.z(), up_left.w()),
        IM_COL32(up_right.x(), up_right.y(), up_right.z(), up_right.w()),
        IM_COL32(bot_right.x(), bot_right.y(), bot_right.z(), bot_right.w()),
        IM_COL32(bot_left.x(), bot_left.y(), bot_left.z(), bot_left.w()));
}

void Painter::fillRectImage(const Rectangle &rect, const Render::Texture2D &texture) {
    ImGui::GetWindowDrawList()->AddImage(reinterpret_cast<ImTextureID>(texture.texture_id),
                                         EigenVector2ToImVec2(rect.minVertex()),
                                         EigenVector2ToImVec2(rect.maxVertex()));
}

void Painter::fillRectText(const Rectangle &rect, const std::string &text) {
    ImVec2 size = ImGui::CalcTextSize(text.c_str(), nullptr, true);
    ImGui::RenderTextClipped(EigenVector2ToImVec2(rect.minVertex()), EigenVector2ToImVec2(rect.maxVertex()),
                             text.c_str(), nullptr, &size);
}

} // namespace Vernon
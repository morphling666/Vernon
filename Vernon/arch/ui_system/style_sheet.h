#ifndef STYLE_SHEET_H
#define STYLE_SHEET_H

#include "geometry/common/bound.hpp"
#include "render/framebuffer.h"

#include <functional>
#include <optional>
#include <queue>
#include <string>
#include <variant>
#include <vector>

namespace Vernon {

// User-defined literal for percentages
inline constexpr double operator"" _px(long double value) { return value; }

inline constexpr double operator"" _px(unsigned long long value) { return value; }

inline constexpr double operator"" _pct(long double value) { return value / 100.0; }

inline constexpr double operator"" _pct(unsigned long long value) { return static_cast<double>(value) / 100.0; }

template <int Dim> using Color = Eigen::Vector<int, Dim>;
struct Rectangle {
    Rectangle(const Eigen::Vector2f &v_min = Eigen::Vector2f(0_pct, 0_pct),
              const Eigen::Vector2f &v_max = Eigen::Vector2f(100_pct, 100_pct), float round = 0.f)
        : aabb(v_min, v_max), uv_min(Eigen::Vector2f(0, 0)), uv_max(Eigen::Vector2f(1, 1)), rounding(round) {}
    Geometry::AxisAlignedBound2f aabb;
    float rounding;
    Eigen::Vector2f uv_min;
    Eigen::Vector2f uv_max;
};

using ScaleFactor = Eigen::Vector2f;
using Position = Eigen::Vector2f;

using Color3 = Color<3>;
using Color4 = Color<4>;

struct Font {
    Color4 color;
    float size;
};

struct MultiColor {
    Color4 up_left;
    Color4 up_right;
    Color4 bot_right;
    Color4 bot_left;
};

class FrameAnimation {
public:
    FrameAnimation() {}
    void start() {}
    void stop() {}

protected:
    std::queue<Render::Texture2D> frame_texture;
};

struct Uri {
    std::string path;
};

using Image = std::variant<Uri, Render::Texture2D>;
struct PlainText {
    std::string content;
};

class UIElement;
class Painter {
public:
    Painter();
    Painter(UIElement *elem);
    void fillRectColor(const Rectangle &rect, const Color4 &color) const;
    void fillRectMultiColor(const Rectangle &rect, const MultiColor &multicolor) const;
    void fillRectImage(const Rectangle &rect, const Render::Texture2D &image) const;
    void fillRectText(const Rectangle &rect, const std::string &text) const;

protected:
    Rectangle calcGlobalRectSize(const Rectangle &rect) const;
    UIElement *_element;
};

using VisualEffectCallback = std::function<void(const Painter &painter)>;

struct VisualEffectLayer {
    template <typename T>
    VisualEffectLayer(const T &layer, const Rectangle &rect = Rectangle()) : visual(layer), region(rect) {}
    std::variant<Color4, MultiColor, Render::Texture2D, PlainText, VisualEffectCallback> visual;
    Rectangle region;
};

class VisualEffect {
public:
    VisualEffect() {}
    int addColor(const Color4 &color, const Rectangle &rect = Rectangle(), int z_index = -1) {
        return addVisualEffectLayer(color, rect, z_index);
    }
    int addMultiColor(const MultiColor &color, const Rectangle &rect = Rectangle(), int z_index = -1) {
        return addVisualEffectLayer(color, rect, z_index);
    }
    int addImage(const Image &image, const Rectangle &rect = Rectangle(), int z_index = -1);
    int addText(const PlainText &text, const Rectangle &rect = Rectangle(), int z_index = -1);
    int addVisualCallback(VisualEffectCallback callback, int z_index = -1);
    void mask(int layer_id);
    void unmask(int layer_id);
    void paint(const Painter &painter);
    void clear();

protected:
    template <typename T>
    int addVisualEffectLayer(const T &layer, const Rectangle &rect = Rectangle(), int z_index = -1) {
        int layer_id = layers.size();
        layers.emplace_back(layer, rect);
        layer_depth.emplace_back(LayerDepth{layer_id, z_index});
        enabled_layer.emplace_back(true);
        std::stable_sort(layer_depth.begin(), layer_depth.end(),
                         [](const LayerDepth &left, const LayerDepth &right) { return left.depth < right.depth; });
        return layer_id;
    }
    struct LayerDepth {
        int layer_id;
        int depth;
    };
    std::vector<VisualEffectLayer> layers;
    std::vector<LayerDepth> layer_depth;
    std::vector<bool> enabled_layer;
};

enum class SizePolicy { Fixed, Relative, Expand };

struct StyleSheet {
    StyleSheet() {
        size_policy = SizePolicy::Relative;
        rounding = 0.0;
        border_width = 0.0;
        visible = true;
    }
    /// background color, be pure color or texture or image path
    VisualEffect visual;
    SizePolicy size_policy;
    // customize position and size according to parent window
    std::optional<Eigen::Vector2f> position;
    std::optional<Eigen::Vector2f> size;
    float rounding;
    float border_width;
    bool visible;
};

} // namespace Vernon

#endif
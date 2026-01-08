#ifndef STYLE_SHEET_H
#define STYLE_SHEET_H

#include "geometry/common/bound.hpp"
#include "render/framebuffer.h"
#include "utils/event.h"
#include "utils/types.h"

#include <functional>
#include <string>
#include <variant>
#include <vector>

namespace vernon {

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
    geometry::AxisAlignedBound2f aabb;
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

struct Uri {
    std::string path;
};

using Image = std::variant<Uri, render::Texture2D>;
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
    void fillRectImage(const Rectangle &rect, const render::Texture2D &image) const;
    void fillRectText(const Rectangle &rect, const std::string &text) const;

protected:
    Rectangle calcGlobalRectSize(const Rectangle &rect) const;
    UIElement *_element;
};

using VisualEffectCallback = std::function<void(const Painter &painter)>;

class VisualEffectLayer : public utils::EventBundle {
public:
    template <typename T>
    VisualEffectLayer(const T &layer, const Rectangle &rect = Rectangle(), i32 depth = -1)
        : visual_(layer), region_(rect), depth_(depth) {}
    void setVisibility(bool visibility) { visible_ = visibility; }
    bool visibility() const { return visible_; }
    i32 depth() const { return depth_; }
    template <typename T> const T *get() const {
        if (std::holds_alternative<T>(visual_)) {
            return &std::get<T>(visual_);
        }
        return nullptr;
    }
    const Rectangle &region() const { return region_; }

private:
    std::variant<Color4, MultiColor, render::Texture2D, PlainText, VisualEffectCallback> visual_;
    Rectangle region_;
    i32 depth_{-1};
    bool visible_{true};
};

class VisualEffect {
public:
    using Iterator = std::vector<std::unique_ptr<VisualEffectLayer>>::iterator;
    using ConstIterator = std::vector<std::unique_ptr<VisualEffectLayer>>::const_iterator;

    VisualEffectLayer *addColor(const Color4 &color, const Rectangle &rect = Rectangle(), int z_index = -1) {
        return addVisualEffectLayer(color, rect, z_index);
    }
    VisualEffectLayer *addMultiColor(const MultiColor &color, const Rectangle &rect = Rectangle(), int z_index = -1) {
        return addVisualEffectLayer(color, rect, z_index);
    }
    VisualEffectLayer *addImage(const Image &image, const Rectangle &rect = Rectangle(), int z_index = -1);
    VisualEffectLayer *addText(const PlainText &text, const Rectangle &rect = Rectangle(), int z_index = -1);
    VisualEffectLayer *addVisualCallback(VisualEffectCallback callback, int z_index = -1);
    ConstIterator begin() const;
    ConstIterator end() const;

    void paint(const Painter &painter);
    void clear();

private:
    template <typename T>
    VisualEffectLayer *addVisualEffectLayer(const T &layer, const Rectangle &rect = Rectangle(), int z_index = -1) {
        const auto &lay = layers_.emplace_back(std::make_unique<VisualEffectLayer>(layer, rect, z_index));
        VisualEffectLayer *lay_ptr = lay.get();
        std::stable_sort(layers_.begin(), layers_.end(),
                         [](const auto &left, const auto &right) { return left->depth() < right->depth(); });
        return lay_ptr;
    }

    std::vector<std::unique_ptr<VisualEffectLayer>> layers_;
};

enum class SizePolicy : u8 { Fixed, Relative, Expand };

struct StyleSheet {
    // size policy
    SizePolicy size_policy{SizePolicy::Relative};
    // customize position and size according to parent window
    Option<Eigen::Vector2f> position;
    Option<Eigen::Vector2f> size;
    f32 rounding{0.0};
    f32 border_width{0.0};
    bool visible{true};
};

} // namespace vernon

#endif
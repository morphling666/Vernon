#ifndef STYLE_SHEET_H
#define STYLE_SHEET_H

#include "geometry/common/boundbox.h"
#include "render/framebuffer.h"

#include <functional>
#include <optional>
#include <queue>
#include <string>
#include <variant>
#include <vector>

namespace Vernon {

using Color = Eigen::Vector4i;
using Rectangle = Geometry::BoundBox2f;

using ScaleFactor = Eigen::Vector2f;
using Position = Eigen::Vector2f;

class ImageLayer {
public:
    ImageLayer() {}
    int addLayer(const Color &color, const Rectangle &rect, int z_index = -1);
    int addLayer(const Render::Texture2D &texture, const Rectangle &rect, int z_index = -1);
    int addLayer(const std::string &text, const Rectangle &rect, int z_index = -1);

    void updateLayerDepth(int layer_id, int z_index);
    void updateLayerRectangle(int layer_id, const Rectangle &rect);
    void updateLayerImage(int layer_id, const Color &color);
    void updateLayerImage(int layer_id, const Render::Texture2D &texture);
    void updateLayerImage(int layer_id, const std::string &text);
    void paint();

protected:
    using LayerProperty = std::pair<std::variant<Color, Render::Texture2D, std::string>, Rectangle>;
    std::vector<LayerProperty> layers;
    std::vector<std::pair<int, int>> layer_depth;
};

enum class SizePolicy { Fixed, Relative, Expand };

struct Transform2D {
    Transform2D() : translate(0, 0), rotate(Eigen::Matrix2f::Identity()), scale(1, 1) {}
    Eigen::Vector2f translate;
    Eigen::Matrix2f rotate;
    Eigen::Vector2f scale;
};

struct RoundedParam {
    RoundedParam();
    float radius;
    int corner_flags;
};

struct StyleSheet {
    StyleSheet() {
        size_policy = SizePolicy::Relative;
        border_width = 1.0;
        visible = true;
    }
    /// background color, be pure color or texture or image path
    std::variant<Color, int, std::string> background_color;
    Transform2D transform;
    SizePolicy size_policy;
    // customize position and size according to parent window
    std::optional<Eigen::Vector2f> position;
    std::optional<Eigen::Vector2f> size;
    RoundedParam rounded_param;
    float border_width;
    bool visible;
};

class Painter {
public:
    Painter();
    void fillRectColor(const Rectangle &rect, const Color &color);
    void fillRectMultiColor(const Rectangle &rect, const Color &up_left, const Color &up_right, const Color &bot_right,
                            const Color &bot_left);
    void fillRectImage(const Rectangle &rect, const Render::Texture2D &texture);
    void fillRectText(const Rectangle &rect, const std::string &text);
};

} // namespace Vernon

#endif
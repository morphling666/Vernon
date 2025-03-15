#ifndef VERNON_WINDOW_H
#define VERNON_WINDOW_H

#include "device_input.h"
#include "render/framebuffer.h"
#include "widget.h"

struct GLFWwindow;
struct ImGuiDockNode;

namespace vernon {

class OpenGLContext;

struct DockConfig {
    bool is_docking = false;
    int dock_id = -1;
    int node_flag = 1;
};
class Window : public Widget {
public:
    Window();
    Window(const std::string &name);
    int &flags() { return _flags; }
    const int &flags() const { return _flags; }
    bool &hideTabBar() { return hide_tabbar; }
    const std::string &name() const { return _name; }
    DockConfig &dockConfig() { return dock_config; }
    void pushStyleSheet() override;
    void popStyleSheet() override;
    void begin() override;
    void updateElementPos() override;
    void updateElementSize() override;
    void end() override;

protected:
    int _flags;
    bool hide_tabbar;
    DockConfig dock_config;
};

struct ViewPort {
    Eigen::Vector2i frame_pos;
    Eigen::Vector2i frame_size;
    Eigen::Vector2f frame_scale;
};

class MainWindow : public Window {
public:
    MainWindow(const std::string &name, int width, int height);
    GLFWwindow *window() { return _window; }
    std::string glslVersion() const { return glsl_version; }
    void initCallback();
    void updateElementPos() override;
    void updateElementSize() override;

    void begin() override;
    void end() override {}
    void destroy() override;
    bool shouldClose();

    // int key, int scancode, int action, int mode
    std::function<void(const KeyboardEvent &)> key_callback;
    // int button, int action, int mods
    std::function<void(const MouseEvent &)> mouse_callback;
    // double xoffset, double yoffset
    std::function<void(const WheelEvent &)> scroll_callback;

protected:
    std::shared_ptr<OpenGLContext> _context;
    GLFWwindow *_window;
    std::string glsl_version;
};

class DockSpace : public UIElement {
public:
    DockSpace();
    void begin() override;
    void updateElementPos() override;
    void updateElementSize() override;
    ImGuiDockNode *getCentralNode();

protected:
    unsigned int dock_id;
};

class SliderFloat : public UIElement {
public:
    SliderFloat(const std::string &name, float val, float v_min, float v_max);
    void begin() override;
    float value() { return _value; }

protected:
    std::string _name;
    float min_value;
    float max_value;
    float _value;
};

} // namespace vernon

#endif
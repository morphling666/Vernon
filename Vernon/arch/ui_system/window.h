#ifndef VERNON_WINDOW_H
#define VERNON_WINDOW_H

#include "device_input.h"
#include "render/framebuffer.h"
#include "widget.h"

struct GLFWwindow;
struct ImGuiDockNode;

namespace Vernon {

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
    void loadImage(const std::string &img);
    void bindTexture(const Render::Texture2D &texture);
    void applyDefaultEventHandler() override;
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
    Render::Texture2D _texture;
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
    GLuint framebufferID() const { return 0; }
    void begin() override;
    void updateElementPos() override;
    void updateElementSize() override;
    void setViewPort(const ViewPort &view_port) { _view_port = view_port; }
    ViewPort &getViewPort() { return _view_port; }
    void drawOnViewPort();
    void render();
    void end() override {}
    void destroy() override;
    bool shouldClose();
    std::function<void()> render_callback;
    // int key, int scancode, int action, int mode
    std::function<void(const KeyboardEvent &)> key_callback;
    // int button, int action, int mods
    std::function<void(const MouseEvent &)> mouse_callback;
    // double xoffset, double yoffset
    std::function<void(const WheelEvent &)> scroll_callback;

protected:
    void defaultRender();
    ViewPort _view_port;
    std::shared_ptr<OpenGLContext> _context;
    GLFWwindow *_window;
    std::string glsl_version;
};

class OpenGLWindow : public Window {
public:
    OpenGLWindow(const std::string &name);
    std::string glslVersion() const { return glsl_version; }
    GLuint framebufferId() const { return framebuffer.framebuffer(); }
    void setViewPort(const ViewPort &view_port) { _view_port = view_port; }
    ViewPort &getViewPort() { return _view_port; }
    void drawOnViewPort();
    void render();
    std::function<void()> render_callback;

protected:
    Render::FrameBuffer framebuffer;
    ViewPort _view_port;
    std::shared_ptr<OpenGLContext> _context;
    std::string glsl_version;
};

class Image : public UIElement {
public:
    Image(const std::string &img_path);
    void pushStyleSheet() override;
    void begin() override;

protected:
    Render::Texture2D _texture;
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

} // namespace Vernon

#endif
#ifndef VERNON_WINDOW_H
#define VERNON_WINDOW_H

#include "device_input.h"
#include "render/framebuffer.h"
#include "ui_element.h"

struct GLFWwindow;
struct ImGuiDockNode;

namespace Vernon {

class OpenGLContext;
class Window : public UIElement {
public:
    Window() : UIElement() {}
    Window(const std::string &name) : UIElement(), _name(name) {}
    int &flags() { return _flags; }
    const int &flags() const { return _flags; }

    void loadImage(const std::string &img);
    void bindTexture(const Render::Texture2D &texture);

    void update() override;
    void updateWindowPos() override;
    void updateWindowSize() override;
    void end() override;
    std::string name() const { return _name; }
    std::function<void()> on_click;
    std::function<void()> on_hover;

protected:
    std::string _name;
    int _flags;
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
    void update() override;
    void updateWindowPos() override;
    void updateWindowSize() override;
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

class Button : public UIElement {
public:
    Button(const std::string &label);
    void update() override;
    std::function<void()> on_click;
    std::function<void()> on_hover;

protected:
    std::string _label;
    bool is_clicked;
    bool is_hover;
};

class Text : public UIElement {
public:
    Text(const std::string &content);
    void setContent(const std::string &content) { _content = content; }
    std::string content() const { return _content; }
    void update() override;

protected:
    std::string _content;
};

class DockWindow : public UIElement {
public:
    DockWindow();
    void update() override;
    ImGuiDockNode *getCentralNode();

protected:
    unsigned int dock_id;
};

class TreeNode : public Window {
public:
    TreeNode(const std::string &name);
    void setNodeName(const std::string &name) { _name = name; }
    void setDefaultOpen(bool open) { is_open = open; }
    void update() override;
    void end() override;
    std::function<void()> on_click;

protected:
    std::string _name;
    bool is_open;
};
class TreeView : public UIElement {
public:
    TreeView(const std::string &name) : UIElement(), _name(name) {}
    void update() override;
    UIElementHandle addTreeNode(UIElementHandle parent_handle, const std::string &name, bool open = true);
    std::shared_ptr<TreeNode> getTreeNode(UIElementHandle handle);
    std::function<void()> update_tree;

protected:
    std::string _name;
};

class SliderFloat : public UIElement {
public:
    SliderFloat(const std::string &name, float val, float v_min, float v_max);
    void update() override;
    float value() { return _value; }

protected:
    std::string _name;
    float min_value;
    float max_value;
    float _value;
};

class MenuBar : public UIElement {
public:
    MenuBar() {}
    void update() override;
};

} // namespace Vernon

#endif
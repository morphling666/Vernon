#ifndef VERNON_WINDOW_H
#define VERNON_WINDOW_H

#include "device_input.h"

#include <eigen3/Eigen/Eigen>
#include <functional>
#include <string>
#include <vector>

struct GLFWwindow;
struct ImGuiDockNode;

namespace Vernon {

class OpenGLContext;
class Application;
typedef int WindowHandle;

class Window {
public:
    Window() : _app(nullptr), _handle(-1), window_flag(0) {}
    Window(const std::string &name) : _name(name), _app(nullptr), _handle(-1), window_flag(0) {}
    int width() const;
    int height() const;
    void setWindowFlag(int flags) { window_flag = flags; }
    Eigen::Vector2f globalPosition() const { return global_pos; }
    Eigen::Vector2f localPosition() const { return local_pos; }
    inline void setTopApplication(Application *app) { _app = app; }
    inline Application *getTopApplication() { return _app; }
    inline void setHanlde(WindowHandle handle) { _handle = handle; }
    inline WindowHandle getHanlde() const { return _handle; }
    virtual void update();
    virtual void updateWindowPos();
    virtual void updateWindowSize();
    virtual void end();
    virtual void destroy() {}
    std::string name() const { return _name; }
    virtual ~Window() {}

protected:
    std::string _name;
    Application *_app;
    WindowHandle _handle;
    int window_flag;
    Eigen::Vector2f size;
    Eigen::Vector2f global_pos;
    Eigen::Vector2f local_pos;
};

class WindowNoEnd : public Window {
public:
    WindowNoEnd() : Window() {}
    WindowNoEnd(const std::string &name) : Window(name) {}
    void end() override {}
};

struct ViewPort {
    Eigen::Vector2i frame_pos;
    Eigen::Vector2i frame_size;
    Eigen::Vector2f frame_scale;
};
class OpenGLWindow : public WindowNoEnd {
public:
    OpenGLWindow(const std::string &name, int width, int height);
    GLFWwindow *window() { return _window; }
    std::string glslVersion() const { return glsl_version; }
    void initCallback();
    unsigned defaultFramebufferObject() const { return 0; }
    void update() override;
    void updateWindowPos() override;
    void updateWindowSize() override;
    void setViewPort(const ViewPort &view_port) { _view_port = view_port; }
    ViewPort &getViewPort() { return _view_port; }
    void drawOnViewPort();
    void render();
    void destroy() override;
    bool shouldClose();
    std::function<void()> render_pass;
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

class Button : public WindowNoEnd {
public:
    Button(const std::string &label);
    void update() override;
    std::function<void()> on_click;
    std::function<void()> on_hover;

protected:
    bool is_clicked;
    bool is_hover;
};

class Text : public WindowNoEnd {
public:
    Text(const std::string &content);
    void setContent(const std::string &content) { _content = content; }
    std::string content() const { return _content; }
    void update() override;

protected:
    std::string _content;
};

class DockWindow : public WindowNoEnd {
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
    bool is_open;
};
class TreeView : public WindowNoEnd {
public:
    TreeView(const std::string &name) : WindowNoEnd(name) {}
    void update() override;
    WindowHandle addTreeNode(WindowHandle parent_handle, const std::string &name, bool open = true);
    std::shared_ptr<TreeNode> getTreeNode(WindowHandle handle);
    std::function<void()> update_tree;
};

class SliderFloat : public WindowNoEnd {
public:
    SliderFloat(const std::string &name, float val, float v_min, float v_max);
    void update() override;
    float value() { return _value; }

protected:
    float min_value;
    float max_value;
    float _value;
};

class MenuBar : public WindowNoEnd {
public:
    MenuBar() {}
    void update() override;
};

} // namespace Vernon

#endif
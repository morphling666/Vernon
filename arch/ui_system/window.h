#ifndef VERNON_WINDOW_H
#define VERNON_WINDOW_H

#include <eigen3/Eigen/Eigen>
#include <functional>
#include <string>
#include <vector>

struct GLFWwindow;
struct ImGuiDockNode;

namespace Vernon {

class OpenGLContext;
typedef int WindowHandle;

class Window {
public:
    Window() : handle(-1) {}
    Window(const std::string &name) : _name(name), handle(-1) {}
    float width() const;
    float height() const;
    virtual void update();
    virtual void end();
    virtual void destroy() {}
    std::string name() const { return _name; }
    virtual ~Window() {}

protected:
    std::string _name;
    WindowHandle handle;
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

class OpenGLWindow : public WindowNoEnd {
public:
    OpenGLWindow(const std::string &name, int width, int height);
    GLFWwindow *window() { return _window; }
    std::string glslVersion() const { return glsl_version; }
    unsigned defaultFramebufferObject() const { return 0; }
    void update() override;
    void render();
    void destroy() override;
    bool shouldClose();
    std::function<void()> render_pass;
    // int key, int scancode, int action, int mode
    std::function<void(int, int, int, int)> key_callback;
    // int button, int action, int mods
    std::function<void(int, int, int)> mouse_callback;
    // double xoffset, double yoffset
    std::function<void(double, double)> scroll_callback;
    // double xpos, double ypos
    // std::function<void(double, double)> cursor_callback;
protected:
    void defaultRender();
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
    std::string &content() { return _content; }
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

} // namespace Vernon

#endif
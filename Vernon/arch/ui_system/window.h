#ifndef VERNON_WINDOW_H
#define VERNON_WINDOW_H

#include "device_input.h"
#include "render/framebuffer.h"
#include "widget.h"

struct SDL_Window;
struct SDL_GLContextState;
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
    Window(std::string name);
    int &flags() { return _flags; }
    const int &flags() const { return _flags; }
    bool &hideTabBar() { return hide_tabbar; }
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
    MainWindow(std::string name, int width, int height);
    SDL_Window *window() const { return window_; }
    SDL_GLContextState *glContext() const { return gl_context_; }
    std::string glslVersion() const { return glsl_version_; }

    void updateElementPos() override;
    void updateElementSize() override;

    void begin() override;
    void end() override {}
    void destroy() override;

protected:
    std::shared_ptr<OpenGLContext> context_;
    SDL_Window *window_{nullptr};
    SDL_GLContextState *gl_context_{nullptr};
    std::string glsl_version_;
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
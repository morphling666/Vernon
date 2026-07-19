#ifndef VERNON_WINDOW_H
#define VERNON_WINDOW_H

#include "device_input.h"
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
    bool begin() override;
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

enum GUIDisplayFlags_ : u64 { Resizable = 0x020UL, FullScreen = 0x001UL, Borderless = 0x0010UL };
using GUIDisplayFlags = u64;

class MainWindow : public Window {
public:
    MainWindow(std::string name, int width, int height, GUIDisplayFlags flags);
    SDL_Window *window() const { return window_; }
    SDL_GLContextState *glContext() const { return gl_context_; }
    std::string glslVersion() const { return glsl_version_; }

    void updateElementPos() override;
    void updateElementSize() override;

    bool begin() override;
    void end() override {}
    void destroy() override;

private:
    GUIDisplayFlags display_flags_;
    std::shared_ptr<OpenGLContext> context_;
    SDL_Window *window_{nullptr};
    SDL_GLContextState *gl_context_{nullptr};
    std::string glsl_version_;
    bool owns_graphics_runtime_{false};
};

class DockSpace : public UIElement {
public:
    DockSpace();
    bool begin() override;
    void updateElementPos() override;
    void updateElementSize() override;
    ImGuiDockNode *getCentralNode();
    unsigned int id() const { return dock_id; }
    /// Queue a window (by ImGui name) to be auto-docked on the next frame.
    void dockWindow(const std::string &window_name) { pending_docks_.push_back(window_name); }

protected:
    unsigned int dock_id{0};
    std::vector<std::string> pending_docks_;
};

} // namespace vernon

#endif
#include "arch/ui_system/window.h"
#include "application.h"
#include "backends/OpenGL/opengl_bootstrap.h"
#include "backends/runtime.h"
#include "imgui.h"
#include "imgui_impl_sdl3.h"
#include "imgui_internal.h"
#include "logger/logger.h"

#include <SDL3/SDL.h>

#include <array>
#include <utility>

namespace vernon {

Window::Window() : Window("") {}

Window::Window(std::string name) : Widget(std::move(name)), _flags(0), hide_tabbar(false) {}

void Window::popStyleSheet() {}

void Window::pushStyleSheet() {
    if (dock_config.is_docking && hide_tabbar) {
        ImGuiWindowClass window_class;
        window_class.DockNodeFlagsOverrideSet = ImGuiDockNodeFlags_NoTabBar;
        ImGui::SetNextWindowClass(&window_class);
        return;
    }
    UIElement::pushStyleSheet();
    if (style_sheet_.position.has_value())
        ImGui::SetNextWindowPos(ImVec2(global_pos_.x(), global_pos_.y()));
    if (style_sheet_.size.has_value())
        ImGui::SetNextWindowSize(ImVec2(size_.x(), size_.y()));
}

bool Window::begin() {
    ImGui::Begin(name_.c_str(), NULL, _flags);
    dock_config.is_docking = ImGui::IsWindowDocked();
    update();
    return true;
}

void Window::updateElementPos() {
    global_pos_.x() = ImGui::GetWindowPos().x;
    global_pos_.y() = ImGui::GetWindowPos().y;
    // utils::println("global pos={}", global_pos);
    if (gui_) {
        if (UIElement *pelem = gui_->parent(handle_)) {
            local_pos_ = global_pos_ - pelem->globalPosition();
            return;
        }
    }
    local_pos_ = global_pos_;
}

void Window::updateElementSize() {
    Eigen::Vector2f old_size = size_;
    size_.x() = ImGui::GetWindowWidth();
    size_.y() = ImGui::GetWindowHeight();
    if ((old_size - size_).norm() > 1e-2) {
        publish<ResizeEvent>(ResizeEvent{old_size, size_});
    }
}

void Window::end() { ImGui::End(); }

MainWindow::MainWindow(std::string name, int width, int height, GUIDisplayFlags flags)
    : Window(std::move(name)), display_flags_(flags) {
    // Setup SDL
    // [If using SDL_MAIN_USE_CALLBACKS: all code below until the main loop starts would likely be your SDL_AppInit()
    // function]
    if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMEPAD)) {
        VERNON_PANIC("Error: SDL_Init(): {}", SDL_GetError());
        return;
    }

    // before create window, we cannot safely get version, at least 3.3 as window hint
    OpenGLVersionInfo info{330, 330, 3, 3};
    // Decide GL+GLSL versions
#if defined(IMGUI_IMPL_OPENGL_ES2)
    // GL ES 2.0 + GLSL 100 (WebGL 1.0)
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, 0);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 2);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
#elif defined(IMGUI_IMPL_OPENGL_ES3)
    // before create window, we cannot safely get version, at least 3.3 as window hint
    info = OpenGLVersionInfo{300, 300, 3, 0};
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, 0);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
#elif defined(__APPLE__)
    // GL 3.3 Core + GLSL 330
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, SDL_GL_CONTEXT_FORWARD_COMPATIBLE_FLAG); // Always required on Mac
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, info.major);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, info.minor);
#else
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, 0);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
#endif

    // Create window with graphics context
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
    SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 8);
    float main_scale = SDL_GetDisplayContentScale(SDL_GetPrimaryDisplay());
    SDL_WindowFlags window_flags = SDL_WINDOW_OPENGL | SDL_WINDOW_HIDDEN | SDL_WINDOW_HIGH_PIXEL_DENSITY;
    if (display_flags_ & SDL_WINDOW_RESIZABLE) {
        window_flags |= SDL_WINDOW_RESIZABLE;
    }
    if (display_flags_ & SDL_WINDOW_BORDERLESS) {
        window_flags |= SDL_WINDOW_BORDERLESS;
    }
    window_ = SDL_CreateWindow(name_.c_str(), (int)(width * main_scale), (int)(height * main_scale), window_flags);
    if (display_flags_ & FullScreen) {
        SDL_SetWindowFullscreen(window_, true);
    }
    if (window_ == nullptr) {
        VERNON_PANIC("Error: SDL_CreateWindow(): {}", SDL_GetError());
        return;
    }
#if defined(IMGUI_IMPL_OPENGL_ES2) || defined(IMGUI_IMPL_OPENGL_ES3) || defined(__APPLE__)
    gl_context_ = SDL_GL_CreateContext(window_);
#else
    // Drivers such as NVIDIA's create exactly the core version requested, so the newest is asked for first: the frame
    // graph's high tier needs the compute shaders of 4.3.
    constexpr std::array<backend::ApiVersion, 5> core_versions{{{4, 6}, {4, 5}, {4, 4}, {4, 3}, {3, 3}}};
    const Option<backend::ApiVersion> &max_version = backend::devicePreference().max_version;
    for (const backend::ApiVersion &version : core_versions) {
        if (max_version && !(version <= *max_version)) {
            continue;
        }
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, static_cast<int>(version.major));
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, static_cast<int>(version.minor));
        gl_context_ = SDL_GL_CreateContext(window_);
        if (gl_context_ != nullptr) {
            break;
        }
    }
#endif
    if (gl_context_ == nullptr) {
        VERNON_PANIC("Error: SDL_GL_CreateContext(): {}", SDL_GetError());
        return;
    }

#if defined(IMGUI_IMPL_OPENGL_ES2) || defined(IMGUI_IMPL_OPENGL_ES3)
    if (!gladLoadGLES2(SDL_GL_GetProcAddress)) {
        VERNON_PANIC("Failed to init GLAD");
        return;
    }
#else
    // Load GL function pointers
    if (!gladLoadGL(SDL_GL_GetProcAddress)) {
        VERNON_PANIC("Failed to init GLAD");
        return;
    }
#endif

    SDL_GL_MakeCurrent(window_, gl_context_);
    SDL_SetWindowPosition(window_, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED);
    SDL_ShowWindow(window_);

    auto initialized = backend::Runtime::initialize(backend::devicePreference().backend);
    if (!initialized) {
        VERNON_PANIC("Failed to initialize graphics runtime: {}", initialized.unwrap_err());
        return;
    }
    owns_graphics_runtime_ = true;
    begin();
}

void MainWindow::updateElementPos() {
    int xpos, ypos;
    SDL_GetWindowPosition(window_, &xpos, &ypos);
    global_pos_.x() = xpos;
    global_pos_.y() = ypos;
    if (gui_) {
        if (UIElement *pelem = gui_->parent(handle_)) {
            local_pos_ = global_pos_ - pelem->globalPosition();
            return;
        }
    }
    local_pos_ = global_pos_;
    // utils::println("global pos={}", global_pos);
}

void MainWindow::updateElementSize() {
    int width, height;
    SDL_GetWindowSize(window_, &width, &height);
    // pixel size
    // SDL_GetWindowSizeInPixels(window_, &width, &height);
    size_.x() = width;
    size_.y() = height;
}

bool MainWindow::begin() {
    updateElementPos();
    updateElementSize();
    return true;
}

void MainWindow::destroy() {
    if (owns_graphics_runtime_) {
        backend::Runtime::shutdown();
        owns_graphics_runtime_ = false;
    }
    SDL_GL_DestroyContext(gl_context_);
    SDL_DestroyWindow(window_);
    SDL_Quit();
}

DockSpace::DockSpace() : UIElement() {}

bool DockSpace::begin() {
    dock_id = ImGui::DockSpaceOverViewport(0, ImGui::GetMainViewport(), ImGuiDockNodeFlags_PassthruCentralNode);
    if (!pending_docks_.empty()) {
        for (const auto &name : pending_docks_) {
            ImGui::DockBuilderDockWindow(name.c_str(), dock_id);
        }
        pending_docks_.clear();
    }
    updateElementPos();
    updateElementSize();
    return true;
}

void DockSpace::updateElementPos() {
    UIElement *parent = gui_->parent(handle_);
    global_pos_ = parent->globalPosition();
    local_pos_ = parent->localPosition();
}

void DockSpace::updateElementSize() {
    UIElement *parent = gui_->parent(handle_);
    size_ = parent->size();
}

ImGuiDockNode *DockSpace::getCentralNode() { return ImGui::DockBuilderGetCentralNode(dock_id); }

} // namespace vernon

#include "application.h"
#include "backends/OpenGL/opengl_impl.h"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "imgui_internal.h"
#include "logger/logger.h"

#include <fstream>
#include <iostream>
#include <sstream>
#include <stdio.h>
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

void Window::begin() {
    ImGui::Begin(name_.c_str(), NULL, _flags);
    dock_config.is_docking = ImGui::IsWindowDocked();
    update();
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
        emit<ResizeEvent>(ResizeEvent{old_size, size_});
    }
}

void Window::end() { ImGui::End(); }

MainWindow::MainWindow(std::string name, int width, int height) : Window(std::move(name)) {
    if (!glfwInit()) {
        VERNON_PANIC("Failed to initialize glfw!");
        return;
    }
    // before create window, we cannot safely get version, at least 3.3 as window hint
    OpenGLVersionInfo info{330, 330, 3, 3};

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, info.major);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, info.minor);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#if defined(__APPLE__)
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE); // Required on Mac
#endif
    // Create window with graphics context
    window_ = glfwCreateWindow(width, height, name_.c_str(), nullptr, nullptr);
    if (window_ == nullptr) {
        const char *desc;
        int code = glfwGetError(&desc);
        VERNON_PANIC("GLFW error {}: {}!", code, (desc ? desc : "unknown"));
        return;
    }
    glfwMakeContextCurrent(window_);
    glfwSwapInterval(0); // Enable vsync
#if defined(WIN32)
    GLenum err = glewInit();
    if (GLEW_OK != err) {
        glfwTerminate();
        VERNON_PANIC("Failed to initialize GLEW, Error: {}!", glewGetErrorString(err));
        return;
    }
#endif

#if defined(__linux__)
    // Load OpenGL functions using GLAD
    if (!gladLoadGL(glfwGetProcAddress)) {
        glfwTerminate();
        VERNON_PANIC("Failed to initialize GLAD!")
        return;
    }
#endif
    // get the actual opengl version
    info = OpenGLBackend::getOpenGLVersionInfo().value();
    glsl_version_ = utils::format("#version {}", info.glsl_version);
    context_ = std::make_shared<OpenGLContext>();
    OpenGLContext::makeContextCurrent(context_.get());
    initCallback();
    begin();
}

void MainWindow::initCallback() {
    glfwSetWindowUserPointer(window_, this);
    glfwSetMouseButtonCallback(window_, [](GLFWwindow *window, int button, int action, int mods) {
        MainWindow *gl_win = (MainWindow *)glfwGetWindowUserPointer(window);
        ImGuiIO &io = ImGui::GetIO();
        // io.AddMouseButtonEvent(button, action == GLFW_PRESS);
        // std::cout << "imgui want capture mouse:" << io.WantCaptureMouse << std::endl;
        if (gl_win->mouse_callback && !io.WantCaptureMouse) {
            double x, y;
            glfwGetCursorPos(window, &x, &y);
            gl_win->mouse_callback(MouseEvent{glfw_modifier_map[mods], glfw_button_map[button], glfw_action_map[action],
                                              Eigen::Vector2f(x, y)});
        }
    });
    glfwSetKeyCallback(window_, [](GLFWwindow *window, int key, int scancode, int action, int mods) {
        MainWindow *gl_win = (MainWindow *)glfwGetWindowUserPointer(window);
        ImGuiIO &io = ImGui::GetIO();
        // io.AddKeyEvent(ImGuiKey_A, action == GLFW_PRESS);
        // std::cout << "imgui want capture key:" << io.WantCaptureKeyboard << std::endl;
        if (gl_win->key_callback && !io.WantCaptureKeyboard)
            gl_win->key_callback(KeyboardEvent{glfw_modifier_map[mods], glfw_key_map[key], glfw_action_map[action]});
    });
    glfwSetCursorPosCallback(window_, [](GLFWwindow *window, double xpos, double ypos) {
        MainWindow *gl_win = (MainWindow *)glfwGetWindowUserPointer(window);
        ImGuiIO &io = ImGui::GetIO();
        bool imgui_want_control = io.WantCaptureKeyboard || io.WantCaptureMouse;
        if (gl_win->mouse_callback && !imgui_want_control) {
            int mouse_left_status = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT);
            int mouse_right_status = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT);
            int shift_modifier = glfwGetKey(window, GLFW_KEY_LEFT_SHIFT);
            int alt_modfier = glfwGetKey(window, GLFW_KEY_LEFT_ALT);
            int control_modfier = glfwGetKey(window, GLFW_KEY_LEFT_CONTROL);
            int super_modfier = glfwGetKey(window, GLFW_KEY_LEFT_SUPER);
            int modifiers = 0;
            if (shift_modifier == GLFW_PRESS) {
                modifiers |= GLFW_MOD_SHIFT;
            }
            if (alt_modfier == GLFW_PRESS) {
                modifiers |= GLFW_MOD_ALT;
            }
            if (control_modfier == GLFW_PRESS) {
                modifiers |= GLFW_MOD_CONTROL;
            }
            if (super_modfier == GLFW_PRESS) {
                modifiers |= GLFW_MOD_SUPER;
            }
            Eigen::Vector2f pos(xpos, ypos);
            if (mouse_left_status == GLFW_PRESS) {
                // left mouse move
                gl_win->mouse_callback(MouseEvent{glfw_modifier_map[modifiers], LeftButton, MouseMove, pos});
            } else if (mouse_right_status == GLFW_PRESS) {
                // right mouse move
                gl_win->mouse_callback(MouseEvent{glfw_modifier_map[modifiers], RightButton, MouseMove, pos});
            } else {
                // no button move
                gl_win->mouse_callback(MouseEvent{glfw_modifier_map[modifiers], NoButton, MouseMove, pos});
            }
        }
    });
    glfwSetScrollCallback(window_, [](GLFWwindow *window, double xoffset, double yoffset) {
        MainWindow *gl_win = (MainWindow *)glfwGetWindowUserPointer(window);
        if (gl_win->scroll_callback)
            gl_win->scroll_callback(WheelEvent{Eigen::Vector2f(xoffset, yoffset)});
    });
}

bool MainWindow::shouldClose() const { return glfwWindowShouldClose(window_); }

void MainWindow::updateElementPos() {
    int xpos, ypos;
    glfwGetWindowPos(window_, &xpos, &ypos);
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
    glfwGetWindowSize(window_, &width, &height);
    size_.x() = width;
    size_.y() = height;
}

void MainWindow::begin() {
    updateElementPos();
    updateElementSize();
}

void MainWindow::destroy() {
    glfwDestroyWindow(window_);
    glfwTerminate();
}

DockSpace::DockSpace() : UIElement() {}

void DockSpace::begin() {
    dock_id = ImGui::DockSpaceOverViewport(0, ImGui::GetMainViewport(), ImGuiDockNodeFlags_PassthruCentralNode);
    // ImGui::DockSpace(ImGui::GetID("Test"), ImVec2(0, 0), ImGuiDockNodeFlags_PassthruCentralNode);
    updateElementPos();
    updateElementSize();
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

SliderFloat::SliderFloat(const std::string &name, float val, float v_min, float v_max)
    : UIElement(), _name(name), min_value(v_min), max_value(v_max), _value(val) {}

void SliderFloat::begin() {
    // ImGui::InputFloat(_name.c_str(), &_value, min_value, max_value);
    ImGui::SliderFloat(_name.c_str(), &_value, min_value, max_value);
}

} // namespace vernon
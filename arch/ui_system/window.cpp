#include "application.h"
#include "backends/OpenGL/opengl_impl.h"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "imgui_internal.h"

#include <fstream>
#include <iostream>
#include <sstream>
#include <stdio.h>
namespace Vernon {

void Window::update() {
    ImGui::Begin(_name.c_str(), NULL, window_flag);
    updateWindowPos();
    updateWindowSize();
    if (ImGui::IsWindowHovered()) {
        // std::cout<<"hover window:"<<_name<<std::endl;
    }
    // std::cout<<"window:"<<_name<<",size="<<size<<std::endl;
}

void Window::updateWindowPos() {
    global_pos.x() = ImGui::GetWindowPos().x;
    global_pos.y() = ImGui::GetWindowPos().y;
    if (_app) {
        Window *pwin = _app->parent(_handle);
        if (pwin)
            local_pos = global_pos - pwin->globalPosition();
    }
    local_pos = global_pos;
}

void Window::updateWindowSize() {
    size.x() = ImGui::GetWindowWidth();
    size.y() = ImGui::GetWindowHeight();
}

void Window::end() { ImGui::End(); }

OpenGLWindow::OpenGLWindow(const std::string &name, int width, int height)
    : WindowNoEnd(name), glsl_version("#version 150") {
    if (!glfwInit())
        return;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE); // 3.2+ only
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
    // Create window with graphics context
    _window = glfwCreateWindow(width, height, name.c_str(), nullptr, nullptr);
    if (_window == nullptr)
        return;
    glfwMakeContextCurrent(_window);
    glfwSwapInterval(1); // Enable vsync
    _context = std::make_shared<OpenGLContext>();
    OpenGLContext::makeContextCurrent(_context.get());
    initCallback();
    update();
    _view_port.frame_pos.setZero();
    _view_port.frame_size.x() = size.x();
    _view_port.frame_size.y() = size.y();
}

void OpenGLWindow::initCallback() {
    glfwSetWindowUserPointer(_window, this);
    glfwSetMouseButtonCallback(_window, [](GLFWwindow *window, int button, int action, int mods) {
        OpenGLWindow *gl_win = (OpenGLWindow *)glfwGetWindowUserPointer(window);
        ImGuiIO &io = ImGui::GetIO();
        // io.AddMouseButtonEvent(button, action == GLFW_PRESS);
        std::cout << "imgui want capture mouse:" << io.WantCaptureMouse << std::endl;
        if (gl_win->mouse_callback && !io.WantCaptureMouse) {
            double x, y;
            glfwGetCursorPos(window, &x, &y);
            gl_win->mouse_callback(MouseEvent(glfw_modifier_map[mods], glfw_button_map[button], glfw_action_map[action],
                                              Eigen::Vector2f(x, y)));
        }
    });
    glfwSetKeyCallback(_window, [](GLFWwindow *window, int key, int scancode, int action, int mods) {
        OpenGLWindow *gl_win = (OpenGLWindow *)glfwGetWindowUserPointer(window);
        ImGuiIO &io = ImGui::GetIO();
        // io.AddKeyEvent(ImGuiKey_A, action == GLFW_PRESS);
        std::cout << "imgui want capture key:" << io.WantCaptureKeyboard << std::endl;
        if (gl_win->key_callback && !io.WantCaptureKeyboard)
            gl_win->key_callback(KeyboardEvent(glfw_modifier_map[mods], glfw_key_map[key], glfw_action_map[action]));
    });
    glfwSetCursorPosCallback(_window, [](GLFWwindow *window, double xpos, double ypos) {
        OpenGLWindow *gl_win = (OpenGLWindow *)glfwGetWindowUserPointer(window);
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
                gl_win->mouse_callback(MouseEvent(glfw_modifier_map[modifiers], LeftButton, MouseMove, pos));
            } else if (mouse_right_status == GLFW_PRESS) {
                // right mouse move
                gl_win->mouse_callback(MouseEvent(glfw_modifier_map[modifiers], RightButton, MouseMove, pos));
            } else {
                // no button move
                gl_win->mouse_callback(MouseEvent(glfw_modifier_map[modifiers], NoButton, MouseMove, pos));
            }
        }
    });
    glfwSetScrollCallback(_window, [](GLFWwindow *window, double xoffset, double yoffset) {
        OpenGLWindow *gl_win = (OpenGLWindow *)glfwGetWindowUserPointer(window);
        if (gl_win->scroll_callback)
            gl_win->scroll_callback(WheelEvent(Eigen::Vector2f(xoffset, yoffset)));
    });
}

bool OpenGLWindow::shouldClose() { return glfwWindowShouldClose(_window); }

void OpenGLWindow::drawOnViewPort() {
    VernonOpenGLBackend.glViewport(_view_port.frame_pos.x(), _view_port.frame_pos.y(), _view_port.frame_size.x(),
                                   _view_port.frame_size.y());
}

void OpenGLWindow::render() {
    defaultRender();
    if (render_pass)
        render_pass();
}

int Window::width() const { return (int)size.x(); }

int Window::height() const { return (int)size.y(); }

void OpenGLWindow::defaultRender() {
    ImVec4 clear_color = ImVec4(0.45f, 0.55f, 0.60f, 1.00f);
    drawOnViewPort();
    glClearColor(0.3, 0.3, 0.3, 1.0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

void OpenGLWindow::updateWindowPos() {
    int xpos, ypos;
    glfwGetWindowPos(_window, &xpos, &ypos);
    global_pos.x() = xpos;
    global_pos.y() = ypos;
    if (_app) {
        Window *pwin = _app->parent(_handle);
        if (pwin)
            local_pos = global_pos - pwin->globalPosition();
    }
    local_pos = global_pos;
}

void OpenGLWindow::updateWindowSize() {
    int width, height;
    glfwGetWindowSize(_window, &width, &height);
    size.x() = width;
    size.y() = height;
}

void OpenGLWindow::update() {
    updateWindowPos();
    updateWindowSize();
}

void OpenGLWindow::destroy() {
    glfwDestroyWindow(_window);
    glfwTerminate();
}

Button::Button(const std::string &label) : WindowNoEnd(label), is_clicked(false), is_hover(false) {
    on_click = []() {};
    on_hover = []() {};
}

void Button::update() {
    if (ImGui::Button(_name.c_str())) {
        on_click();
        // std::cout << "button click" << std::endl;
    }
    is_clicked = ImGui::IsItemClicked();
    is_hover = ImGui::IsItemHovered();
    if (is_hover) {
        on_hover();
        // std::cout << "button hover" << std::endl;
    }
    updateWindowPos();
    updateWindowSize();
    // std::cout<<"window:"<<_name<<",size="<<size<<std::endl;
}

Text::Text(const std::string &content) : _content(content) {}

void Text::update() {
    ImGui::Text("%s", _content.c_str());
    updateWindowPos();
    updateWindowSize();
    // std::cout<<"window:"<<_name<<",size="<<size<<std::endl;
}

DockWindow::DockWindow() {}

void DockWindow::update() {
    dock_id = ImGui::DockSpaceOverViewport(ImGui::GetMainViewport(), ImGuiDockNodeFlags_PassthruCentralNode);
    Window *parent_window = _app->parent(_handle);
    if (parent_window && dynamic_cast<OpenGLWindow *>(parent_window)) {
        OpenGLWindow *gl_win = dynamic_cast<OpenGLWindow *>(parent_window);
        Eigen::Vector2f &scale = gl_win->getViewPort().frame_scale;
        int display_w, display_h;
        glfwGetFramebufferSize(gl_win->window(), &display_w, &display_h);
        ImVec2 size = ImGui::GetMainViewport()->Size;
        ImVec2 pos = ImGui::GetMainViewport()->Pos;
        ImGuiDockNode *node = getCentralNode();
        gl_win->getViewPort().frame_pos =
            Eigen::Vector2i(scale.x() * (node->Pos.x - pos.x),
                            display_h - scale.y() * node->Pos.y + scale.y() * pos.y - scale.y() * node->Size.y);
        gl_win->getViewPort().frame_size = Eigen::Vector2i(scale.x() * node->Size.x, scale.y() * node->Size.y);
    }
}

ImGuiDockNode *DockWindow::getCentralNode() { return ImGui::DockBuilderGetCentralNode(dock_id); }

void TreeView::update() {
    if (update_tree)
        update_tree();
}

WindowHandle TreeView::addTreeNode(WindowHandle parent_handle, const std::string &name, bool open) {
    WindowHandle hd = _app->buildWindow<TreeNode>(parent_handle, name);
    _app->getWindow<TreeNode>(hd)->setDefaultOpen(open);
    return hd; // _app->buildWindow<TreeNode>(parent_handle, name);
}

std::shared_ptr<TreeNode> TreeView::getTreeNode(WindowHandle handle) { return _app->getWindow<TreeNode>(handle); }

TreeNode::TreeNode(const std::string &name) : Window(name), is_open(false) {
    // on_click = [this]() {
    //     is_open = !is_open;
    // };
}

void TreeNode::update() {
    Window *window = _app->parent(_handle);
    if (dynamic_cast<TreeNode *>(window)) {
        TreeNode *node = dynamic_cast<TreeNode *>(window);
        if (node->is_open) {
            ImGui::SetNextItemOpen(is_open);
            is_open = ImGui::TreeNode(_name.c_str());
            if (ImGui::IsItemClicked() && on_click) {
                on_click();
            }
        } else {
            is_open = false;
        }
    } else {
        ImGui::SetNextItemOpen(is_open);
        is_open = ImGui::TreeNode(_name.c_str());
        if (ImGui::IsItemClicked() && on_click) {
            on_click();
        }
    }
}

void TreeNode::end() {
    Window *window = _app->parent(_handle);
    if (dynamic_cast<TreeNode *>(window)) {
        TreeNode *node = dynamic_cast<TreeNode *>(window);
        if (node->is_open) {
            if (is_open)
                ImGui::TreePop();
        }
    } else {
        if (is_open)
            ImGui::TreePop();
    }
}

SliderFloat::SliderFloat(const std::string &name, float val, float v_min, float v_max)
    : WindowNoEnd(name), min_value(v_min), max_value(v_max), _value(val) {}

void SliderFloat::update() { ImGui::InputFloat(_name.c_str(), &_value, min_value, max_value); }

void MenuBar::update() {
    if (ImGui::BeginMenuBar()) {
        if (ImGui::BeginMenu("File")) {
            if (ImGui::MenuItem("Open", "Ctrl+O")) {
                // open urdf file
            }
            if (ImGui::MenuItem("Save", "Ctrl+S")) {
                // save urdf file
            }
            if (ImGui::MenuItem("Save as")) {
                // save as urdf/sdf file
            }
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("Edit")) {
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("View")) {
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("Help")) {
            if (ImGui::MenuItem("Version")) {
                // open urdf file
            }
            ImGui::EndMenu();
        }
        ImGui::EndMenuBar();
    }
}

} // namespace Vernon
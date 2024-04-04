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
namespace Vernon {

Window::Window() : Window("") {}

Window::Window(const std::string &name) : Widget(name), _flags(0), hide_tabbar(false) { applyDefaultEventHandler(); }

void Window::applyDefaultEventHandler() {
    addEventHandler<PaintEvent>([this](const PaintEvent &event) {
        if (_texture.valid) {
            Painter painter;
            painter.fillRectImage(Rectangle(global_pos, global_pos + _size), _texture);
            // ImGui::GetWindowDrawList()->AddImage(
            //     reinterpret_cast<ImTextureID>(_texture.texture_id), ImVec2(global_pos.x(), global_pos.y()),
            //     ImVec2(global_pos.x() + _size.x(), global_pos.y() + _size.y()), ImVec2(0, 1), ImVec2(1, 0));
            // ImGui::GetWindowDrawList()->AddImage(
            //     reinterpret_cast<ImTextureID>(_texture.texture_id), ImVec2(global_pos.x(), global_pos.y()),
            //     ImVec2(global_pos.x() + _size.x(), global_pos.y() + _size.y()));
        }
    });
}

void Window::popStyleSheet() {}

void Window::pushStyleSheet() {
    if (dock_config.is_docking && hide_tabbar) {
        ImGuiWindowClass window_class;
        window_class.DockNodeFlagsOverrideSet = ImGuiDockNodeFlags_NoTabBar;
        ImGui::SetNextWindowClass(&window_class);
        return;
    }
    UIElement::pushStyleSheet();
    if (style_sheet.position.has_value())
        ImGui::SetNextWindowPos(ImVec2(global_pos.x(), global_pos.y()));
    if (style_sheet.size.has_value())
        ImGui::SetNextWindowSize(ImVec2(_size.x(), _size.y()));
}

void Window::begin() {
    Utils::println("window begin");
    ImGui::Begin(_name.c_str(), NULL, _flags);
    if (ImGui::IsWindowDocked()) {
        dock_config.is_docking = true;
    } else {
        dock_config.is_docking = false;
    }
    updateElementPos();
    updateElementSize();
    ImGuiIO &io = ImGui::GetIO();
    // event-driven handler
    MouseEvent mouse_event(NoModifier, NoButton, NoAction, Eigen::Vector2f(io.MousePos.x, io.MousePos.y));
    if (ImGui::IsWindowHovered()) {
        mouse_event.action() = MouseMove;
    }
    emit<MouseEvent>(mouse_event);
    if (ImGui::BeginDragDropTargetCustom(
            ImRect(global_pos.x(), global_pos.y(), global_pos.x() + _size.x(), global_pos.y() + _size.y()),
            ImGui::GetID(_name.c_str()))) {
        emit<MouseDropEvent>(MouseDropEvent{});
        ImGui::EndDragDropTarget();
    }
    emit<PaintEvent>(PaintEvent{this});
}

void Window::loadImage(const std::string &img) { _texture.createTexture(img, GL_RGB, GL_UNSIGNED_BYTE); }

void Window::bindTexture(const Render::Texture2D &texture) { _texture = texture; }

void Window::updateElementPos() {
    global_pos.x() = ImGui::GetWindowPos().x;
    global_pos.y() = ImGui::GetWindowPos().y;
    // Utils::println("global pos={}", global_pos);
    if (top_application) {
        if (UIElement *pelem = top_application->parent(_handle)) {
            local_pos = global_pos - pelem->globalPosition();
            return;
        }
    }
    local_pos = global_pos;
}

void Window::updateElementSize() {
    Eigen::Vector2f old_size = _size;
    _size.x() = ImGui::GetWindowWidth();
    _size.y() = ImGui::GetWindowHeight();
    if ((old_size - _size).norm() > 1e-2) {
        emit<ResizeEvent>(ResizeEvent{old_size, _size});
    }
}

void Window::end() { ImGui::End(); }

MainWindow::MainWindow(const std::string &name, int width, int height) : Window(name), glsl_version("#version 150") {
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
    begin();
    _view_port.frame_pos.setZero();
    _view_port.frame_size.x() = _size.x();
    _view_port.frame_size.y() = _size.y();
}

void MainWindow::initCallback() {
    glfwSetWindowUserPointer(_window, this);
    glfwSetMouseButtonCallback(_window, [](GLFWwindow *window, int button, int action, int mods) {
        MainWindow *gl_win = (MainWindow *)glfwGetWindowUserPointer(window);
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
        MainWindow *gl_win = (MainWindow *)glfwGetWindowUserPointer(window);
        ImGuiIO &io = ImGui::GetIO();
        // io.AddKeyEvent(ImGuiKey_A, action == GLFW_PRESS);
        std::cout << "imgui want capture key:" << io.WantCaptureKeyboard << std::endl;
        if (gl_win->key_callback && !io.WantCaptureKeyboard)
            gl_win->key_callback(KeyboardEvent(glfw_modifier_map[mods], glfw_key_map[key], glfw_action_map[action]));
    });
    glfwSetCursorPosCallback(_window, [](GLFWwindow *window, double xpos, double ypos) {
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
        MainWindow *gl_win = (MainWindow *)glfwGetWindowUserPointer(window);
        if (gl_win->scroll_callback)
            gl_win->scroll_callback(WheelEvent(Eigen::Vector2f(xoffset, yoffset)));
    });
}

bool MainWindow::shouldClose() { return glfwWindowShouldClose(_window); }

void MainWindow::drawOnViewPort() {
    VernonOpenGLBackend.glViewport(_view_port.frame_pos.x(), _view_port.frame_pos.y(), _view_port.frame_size.x(),
                                   _view_port.frame_size.y());
}

void MainWindow::render() {
    // defaultRender();
    if (render_callback)
        render_callback();
}

void MainWindow::defaultRender() {
    ImVec4 clear_color = ImVec4(0.45f, 0.55f, 0.60f, 1.00f);
    drawOnViewPort();
    glClearColor(0.3, 0.3, 0.3, 1.0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

void MainWindow::updateElementPos() {
    int xpos, ypos;
    glfwGetWindowPos(_window, &xpos, &ypos);
    global_pos.x() = xpos;
    global_pos.y() = ypos;
    if (top_application) {
        if (UIElement *pelem = top_application->parent(_handle)) {
            local_pos = global_pos - pelem->globalPosition();
            return;
        }
    }
    local_pos = global_pos;
    // Utils::println("global pos={}", global_pos);
}

void MainWindow::updateElementSize() {
    int width, height;
    glfwGetWindowSize(_window, &width, &height);
    _size.x() = width;
    _size.y() = height;
}

void MainWindow::begin() {
    updateElementPos();
    updateElementSize();
}

void MainWindow::destroy() {
    glfwDestroyWindow(_window);
    glfwTerminate();
}

OpenGLWindow::OpenGLWindow(const std::string &name) : Window(name), framebuffer(1280, 720) {
    render_callback = [this]() {
        glClearColor(0.3, 0.3, 0.3, 1.0);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    };
    _texture.texture_id = framebuffer.texture();
    _texture.valid = true;
}

void OpenGLWindow::drawOnViewPort() {
    VernonOpenGLBackend.glViewport(global_pos.x(), global_pos.y(), _size.x() * 2, _size.y() * 2);
}

void OpenGLWindow::render() {
    // framebuffer.resize(1280, 720);
    // framebuffer.resize(size.x(), size.y());
    glViewport(0, 0, 1280, 720);
    // drawOnViewPort();
    framebuffer.bind();
    render_callback();
    framebuffer.unbind();
}

Image::Image(const std::string &img_path) : UIElement() { _texture.createTexture(img_path, GL_RGBA, GL_UNSIGNED_BYTE); }

void Image::pushStyleSheet() {
    UIElement::pushStyleSheet();
    ImGui::SetCursorPos(ImVec2(local_pos.x(), local_pos.y()));
}

void Image::begin() {
    ImGui::Image(reinterpret_cast<ImTextureID>(_texture.texture_id), ImVec2(_size.x(), _size.y()));
    updateElementPos();
    updateElementSize();
    emit<PaintEvent>(PaintEvent{this});
}

DockSpace::DockSpace() : UIElement() {}

void DockSpace::begin() {
    dock_id = ImGui::DockSpaceOverViewport(ImGui::GetMainViewport(), ImGuiDockNodeFlags_PassthruCentralNode);
    // ImGui::DockSpace(ImGui::GetID("Test"), ImVec2(0, 0), ImGuiDockNodeFlags_PassthruCentralNode);
    updateElementPos();
    updateElementSize();
}

void DockSpace::updateElementPos() {
    UIElement *parent = top_application->parent(_handle);
    global_pos = parent->globalPosition();
    local_pos = parent->localPosition();
}

void DockSpace::updateElementSize() {
    UIElement *parent = top_application->parent(_handle);
    _size = parent->size();
}

ImGuiDockNode *DockSpace::getCentralNode() { return ImGui::DockBuilderGetCentralNode(dock_id); }

SliderFloat::SliderFloat(const std::string &name, float val, float v_min, float v_max)
    : UIElement(), _name(name), min_value(v_min), max_value(v_max), _value(val) {}

void SliderFloat::begin() {
    // ImGui::InputFloat(_name.c_str(), &_value, min_value, max_value);
    ImGui::SliderFloat(_name.c_str(), &_value, min_value, max_value);
}

} // namespace Vernon
#include "window.h"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "imgui_internal.h"

#include <fstream>
#include <iostream>
#include <sstream>
#include <stdio.h>
#define GL_SILENCE_DEPRECATION
#if defined(IMGUI_IMPL_OPENGL_ES2)
#include <GLES2/gl2.h>
#endif
#define GLFW_INCLUDE_GLCOREARB
#include "backends/OpenGL/opengl_impl.h"
#include <GLFW/glfw3.h> // Will drag system OpenGL headers
namespace Vernon {

void Window::update() {
    ImGui::Begin(_name.c_str());
    size.x() = ImGui::GetWindowWidth();
    size.y() = ImGui::GetWindowHeight();
    // std::cout<<"window:"<<_name<<",size="<<size<<std::endl;
}

void Window::end() { ImGui::End(); }

static void glfw_error_callback(int error, const char *description) {
    fprintf(stderr, "GLFW Error %d: %s\n", error, description);
}

OpenGLWindow::OpenGLWindow(const std::string &name, int width, int height)
    : WindowNoEnd(name), glsl_version("#version 150") {
    glfwSetErrorCallback(glfw_error_callback);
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
}

bool OpenGLWindow::shouldClose() { return glfwWindowShouldClose(_window); }

void OpenGLWindow::render() {
    defaultRender();
    if (render_pass)
        render_pass();
}

float Window::width() const { return size.x(); }

float Window::height() const { return size.y(); }

void OpenGLWindow::defaultRender() {
    ImVec4 clear_color = ImVec4(0.45f, 0.55f, 0.60f, 1.00f);
    int display_w, display_h;
    glfwGetFramebufferSize(_window, &display_w, &display_h);
    glViewport(0, 0, display_w, display_h);
    glClearColor(clear_color.x * clear_color.w, clear_color.y * clear_color.w, clear_color.z * clear_color.w,
                 clear_color.w);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

void OpenGLWindow::update() {
    // int display_w, display_h;
    // glfwGetFramebufferSize(_window, &display_w, &display_h);
    // size.x() = display_w;
    // size.y() = display_h;
    // std::cout<<"window:"<<_name<<",size="<<size<<std::endl;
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
    size.x() = ImGui::GetWindowWidth();
    size.y() = ImGui::GetWindowHeight();
    // std::cout<<"window:"<<_name<<",size="<<size<<std::endl;
}

Text::Text(const std::string &content) : _content(content) {}

void Text::update() {
    ImGui::Text("%s", _content.c_str());
    size.x() = ImGui::GetWindowWidth();
    size.y() = ImGui::GetWindowHeight();
    // std::cout<<"window:"<<_name<<",size="<<size<<std::endl;
}

DockWindow::DockWindow() {}
void DockWindow::update() {
    dock_id = ImGui::DockSpaceOverViewport(ImGui::GetMainViewport(), ImGuiDockNodeFlags_PassthruCentralNode);
}

ImGuiDockNode *DockWindow::getCentralNode() { return ImGui::DockBuilderGetCentralNode(dock_id); }

} // namespace Vernon
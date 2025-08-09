#include "py_gui.h"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "imgui_internal.h"
#include "logger/logger.h"
#include "scene/assets.h"

#include <fstream>
#include <iostream>
#include <sstream>
#include <stdio.h>
#define GL_SILENCE_DEPRECATION
#if defined(IMGUI_IMPL_OPENGL_ES2)
#include <GLES2/gl2.h>
#endif
#define GLFW_INCLUDE_GLCOREARB
#include <GLFW/glfw3.h> // Will drag system OpenGL headers

namespace vernon {

PyGUI::PyGUI(int width, int height) : gui_("GUI", width, height) {
    // auto enable docking
    gui_.buildElement<DockSpace>();
}

UIElementHandle PyGUI::buildWindow(std::string name) {
    Window *window = gui_.buildElement<Window>(std::move(name));
    return window->handle();
}

UIElementHandle PyGUI::buildText(std::string content) {
    Text *text = gui_.buildElement<Text>(content);
    return text->handle();
}

void PyGUI::addChild(UIElementHandle parent, UIElementHandle child) { gui_.buildDependency(child, parent); }

bool PyGUI::shouldClose() const { return gui_.shouldClose(); }

void PyGUI::update() { gui_.update(); }

void PyGUI::postUpdate() { gui_.postUpdate(); }

GUI &PyGUI::getGUI() { return gui_; }

} // namespace vernon
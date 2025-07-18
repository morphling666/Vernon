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

PyGUI::PyGUI(int width, int height) : gui_("GUI", width, height) {}

bool PyGUI::shouldClose() const { return gui_.shouldClose(); }

void PyGUI::update() { gui_.update(); }

void PyGUI::postUpdate() { gui_.postUpdate(); }

} // namespace vernon
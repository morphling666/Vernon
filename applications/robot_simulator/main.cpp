#include "editor.h"
#include "env.h"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "imgui_internal.h"
#include "render/material/material.h"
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

void exampleWindow() {
    // ImGui::Begin("Hello, world!");
    // ImGui::ColorEdit3("clear color", (float*)&clear_color);
    // ImGui::PushStyleColor(0, clear_color);
    // if (ImGui::Button("Button")) {
    //     // Buttons return true when clicked (most widgets return true when edited/activated)
    //     counter++;
    // }
    // ImGui::PopStyleColor();
    // ImGui::SameLine();
    // ImGui::Text("counter = %d", counter);
    // ImGui::Text("Application average %.3f ms/frame (%.1f FPS)", 1000.0f / io.Framerate, io.Framerate);
    // ImGui::End();
}

int main() {
    Vernon::World::createWorld("robot");
    Vernon::RobotSim simulator;
    simulator.run();
    Vernon::Render::MaterialLibrary::instance().clearMaterialLibrary();
    return 0;
}
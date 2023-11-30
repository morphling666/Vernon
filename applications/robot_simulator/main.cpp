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
#include "arch/ui_system/application.h"
#include "render/Shader.h"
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
    Vernon::Application app;
    Vernon::WindowHandle glw = app.buildWindow<Vernon::OpenGLWindow>(-1, "Robot Simulator", 1280, 720);
    Vernon::WindowHandle dock = app.buildWindow<Vernon::DockWindow>(glw);
    // first window
    Vernon::WindowHandle wd = app.buildWindow<Vernon::Window>(dock, "Hello World");
    Vernon::WindowHandle btn = app.buildWindow<Vernon::Button>(wd, "Test Button");
    // second window
    Vernon::WindowHandle wd2 = app.buildWindow<Vernon::Window>(dock, "Window2");
    Vernon::WindowHandle text2 = app.buildWindow<Vernon::Text>(wd2, "Window2 content");
    // third window
    Vernon::WindowHandle wd3 = app.buildWindow<Vernon::Window>(dock, "Window3");
    Vernon::WindowHandle text3 = app.buildWindow<Vernon::Text>(wd3, "Window3 content");
    // fourth window
    Vernon::WindowHandle wd4 = app.buildWindow<Vernon::Window>(dock, "Window4");
    Vernon::WindowHandle text4 = app.buildWindow<Vernon::Text>(wd4, "Window4 content");
    app.finalize(glw);
    // Our state
    Vernon::Render::Shader shader;
    shader.shaderInit("vert.glsl", "frag.glsl");
    float vertices[] = {
        -0.5f, -0.5f, 0.0f, // left
        0.5f,  -0.5f, 0.0f, // right
        0.0f,  0.5f,  0.0f  // top
    };
    unsigned int VBO, VAO;
    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glGenBuffers(1, &VBO);
    // bind the Vertex Array Object first, then bind and set vertex buffer(s), and then configure vertex attributes(s).
    VernonOpenGLBackend.glBindVertexArray(VAO);

    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, sizeof(vertices), vertices, GL_STATIC_DRAW);

    VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    VernonOpenGLBackend.glEnableVertexAttribArray(0);

    // note that this is allowed, the call to glVertexAttribPointer registered VBO as the vertex attribute's bound
    // vertex buffer object so afterwards we can safely unbind
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, 0);

    // You can unbind the VAO afterwards so other VAO calls won't accidentally modify this VAO, but this rarely happens.
    // Modifying other VAOs requires a call to glBindVertexArray anyways so we generally don't unbind VAOs (nor VBOs)
    // when it's not directly necessary.
    VernonOpenGLBackend.glBindVertexArray(0);
    std::shared_ptr<Vernon::OpenGLWindow> gl_win = std::dynamic_pointer_cast<Vernon::OpenGLWindow>(app.getWindow(glw));
    ImVec4 clear_color = ImVec4(0.45f, 0.55f, 0.60f, 1.00f);
    gl_win->render_pass = [&]() {
        ImVec2 currentCurPos = ImGui::GetMousePos();
        std::dynamic_pointer_cast<Vernon::Text>(app.getWindow(text2))->content() =
            "pos x=" + std::to_string(currentCurPos.x) + ",pos y=" + std::to_string(currentCurPos.y);
        // std::cout<<"pos x="<<currentCurPos.x<<",pos y="<<currentCurPos.y<<std::endl;
        int display_w, display_h;
        glfwGetFramebufferSize(gl_win->window(), &display_w, &display_h);
        std::shared_ptr<Vernon::DockWindow> dock_win =
            std::dynamic_pointer_cast<Vernon::DockWindow>(app.getWindow(dock));
        ImVec2 size = ImGui::GetMainViewport()->Size;
        ImVec2 pos = ImGui::GetMainViewport()->Pos;
        ImGuiDockNode *node = dock_win->getCentralNode();
        // glViewport(0, 0, display_w, display_h);
        VernonOpenGLBackend.glViewport(2 * node->Pos.x - 2 * pos.x,
                                       display_h - 2 * node->Pos.y + 2 * pos.y - 2 * node->Size.y, 2 * node->Size.x,
                                       2 * node->Size.y);
        // printf("pos x=%f,y=%f, size x=%f, y=%f\n", node->Pos.x, node->Pos.y, node->Size.x, node->Size.y);
        VernonOpenGLBackend.glClearColor(clear_color.x * clear_color.w, clear_color.y * clear_color.w,
                                         clear_color.z * clear_color.w, clear_color.w);
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        // draw our first triangle
        shader.shaderBind();
        VernonOpenGLBackend.glBindVertexArray(VAO); // seeing as we only have a single VAO there's no need to bind it
                                                    // every time, but we'll do so to keep things a bit more organized
        VernonOpenGLBackend.glDrawArrays(GL_TRIANGLES, 0, 3);
    };
    app.run();
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    return 0;
}
#include "application.h"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "imgui_internal.h"
#include "utils/utils.h"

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

namespace Vernon {

Application::Application() {
    // // Setup Dear ImGui context
    // IMGUI_CHECKVERSION();
    // ImGui::CreateContext();
    // ImGuiIO& io = ImGui::GetIO();
    // io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;     // Enable Keyboard Controls
    // io.ConfigFlags |= ImGuiConfigFlags_NavEnableGamepad;      // Enable Gamepad Controls
    // io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;         // Enable Docking
    // io.ConfigFlags |= ImGuiConfigFlags_ViewportsEnable;
    // // Setup Dear ImGui style
    // ImGui::StyleColorsDark();
    // //ImGui::StyleColorsLight();
    // // When viewports are enabled we tweak WindowRounding/WindowBg so platform windows can look identical to regular
    // ones. ImGuiStyle& style = ImGui::GetStyle(); if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable)
    // {
    //     style.WindowRounding = 0.0f;
    //     style.Colors[ImGuiCol_WindowBg].w = 1.0f;
    // }
    // // Load Fonts
    // // - If no fonts are loaded, dear imgui will use the default font. You can also load multiple fonts and use
    // ImGui::PushFont()/PopFont() to select them.
    // // - AddFontFromFileTTF() will return the ImFont* so you can store it if you need to select the font among
    // multiple.
    // // - If the file cannot be loaded, the function will return a nullptr. Please handle those errors in your
    // application (e.g. use an assertion, or display an error and quit).
    // // - The fonts will be rasterized at a given size (w/ oversampling) and stored into a texture when calling
    // ImFontAtlas::Build()/GetTexDataAsXXXX(), which ImGui_ImplXXXX_NewFrame below will call.
    // // - Use '#define IMGUI_ENABLE_FREETYPE' in your imconfig file to use Freetype for higher quality font rendering.
    // // - Read 'docs/FONTS.md' for more instructions and details.
    // // - Remember that in C/C++ if you want to include a backslash \ in a string literal you need to write a double
    // backslash \\ !
    // // - Our Emscripten build process allows embedding fonts to be accessible at runtime from the "fonts/" folder.
    // See Makefile.emscripten for details.
    // //io.Fonts->AddFontDefault();
    // //io.Fonts->AddFontFromFileTTF("c:\\Windows\\Fonts\\segoeui.ttf", 18.0f);
    // //io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/DroidSans.ttf", 16.0f);
    // io.Fonts->AddFontFromFileTTF("/Users/yuanxinyu/Vernon/external/imgui/misc/fonts/DroidSans.ttf", 16.0f);
    // //io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/Roboto-Medium.ttf", 16.0f);
    // //io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/Cousine-Regular.ttf", 15.0f);
    // //io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/Karla-Regular.ttf", 16.0f);
    // //io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/ProggyClean.ttf", 16.0f);
    // //io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/ProggyTiny.ttf", 16.0f);
    // //ImFont* font = io.Fonts->AddFontFromFileTTF("c:\\Windows\\Fonts\\ArialUni.ttf", 18.0f, nullptr,
    // io.Fonts->GetGlyphRangesJapanese());
    // //IM_ASSERT(font != nullptr);
}

WindowHandle Application::allocateHandle() { return Utils::firstMissingNonNegative(used_handle); }

void Application::finalize(WindowHandle gl_handle) {
    // Setup Dear ImGui context
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard; // Enable Keyboard Controls
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableGamepad;  // Enable Gamepad Controls
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;     // Enable Docking
    io.ConfigFlags |= ImGuiConfigFlags_ViewportsEnable;
    // Setup Dear ImGui style
    ImGui::StyleColorsDark();
    // ImGui::StyleColorsLight();
    // When viewports are enabled we tweak WindowRounding/WindowBg so platform windows can look identical to regular
    // ones.
    ImGuiStyle &style = ImGui::GetStyle();
    if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable) {
        style.WindowRounding = 0.0f;
        style.Colors[ImGuiCol_WindowBg].w = 1.0f;
    }
    // Load Fonts
    // - If no fonts are loaded, dear imgui will use the default font. You can also load multiple fonts and use
    // ImGui::PushFont()/PopFont() to select them.
    // - AddFontFromFileTTF() will return the ImFont* so you can store it if you need to select the font among multiple.
    // - If the file cannot be loaded, the function will return a nullptr. Please handle those errors in your
    // application (e.g. use an assertion, or display an error and quit).
    // - The fonts will be rasterized at a given size (w/ oversampling) and stored into a texture when calling
    // ImFontAtlas::Build()/GetTexDataAsXXXX(), which ImGui_ImplXXXX_NewFrame below will call.
    // - Use '#define IMGUI_ENABLE_FREETYPE' in your imconfig file to use Freetype for higher quality font rendering.
    // - Read 'docs/FONTS.md' for more instructions and details.
    // - Remember that in C/C++ if you want to include a backslash \ in a string literal you need to write a double
    // backslash \\ !
    // - Our Emscripten build process allows embedding fonts to be accessible at runtime from the "fonts/" folder. See
    // Makefile.emscripten for details.
    // io.Fonts->AddFontDefault();
    // io.Fonts->AddFontFromFileTTF("c:\\Windows\\Fonts\\segoeui.ttf", 18.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/DroidSans.ttf", 16.0f);
    io.Fonts->AddFontFromFileTTF("/Users/yuanxinyu/Vernon/external/imgui/misc/fonts/DroidSans.ttf", 16.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/Roboto-Medium.ttf", 16.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/Cousine-Regular.ttf", 15.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/Karla-Regular.ttf", 16.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/ProggyClean.ttf", 16.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/ProggyTiny.ttf", 16.0f);
    // ImFont* font = io.Fonts->AddFontFromFileTTF("c:\\Windows\\Fonts\\ArialUni.ttf", 18.0f, nullptr,
    // io.Fonts->GetGlyphRangesJapanese()); IM_ASSERT(font != nullptr);
    ogl_window = std::dynamic_pointer_cast<OpenGLWindow>(window_map[gl_handle]).get();
    ogl_handle = gl_handle;
    // Setup Platform/Renderer backends
    ImGui_ImplGlfw_InitForOpenGL(ogl_window->window(), true);
    ImGui_ImplOpenGL3_Init(ogl_window->glslVersion().c_str());

    glfwSetWindowUserPointer(ogl_window->window(), ogl_window);
    glfwSetMouseButtonCallback(ogl_window->window(), [](GLFWwindow *window, int button, int action, int mods) {
        OpenGLWindow *gl_win = (OpenGLWindow *)glfwGetWindowUserPointer(window);
        if (gl_win->mouse_callback)
            gl_win->mouse_callback(button, action, mods);
    });
    glfwSetKeyCallback(ogl_window->window(), [](GLFWwindow *window, int key, int scancode, int action, int mode) {
        OpenGLWindow *gl_win = (OpenGLWindow *)glfwGetWindowUserPointer(window);
        if (gl_win->key_callback)
            gl_win->key_callback(key, scancode, action, mode);
    });
    // glfwSetCursorPosCallback(ogl_window->window(), [](GLFWwindow* window, double xpos, double ypos) {
    //     OpenGLWindow* gl_win = (OpenGLWindow*)glfwGetWindowUserPointer(window);
    //     if (gl_win->cursor_callback)
    //         gl_win->cursor_callback(xpos, ypos);
    // });
    glfwSetScrollCallback(ogl_window->window(), [](GLFWwindow *window, double xoffset, double yoffset) {
        OpenGLWindow *gl_win = (OpenGLWindow *)glfwGetWindowUserPointer(window);
        if (gl_win->scroll_callback)
            gl_win->scroll_callback(xoffset, yoffset);
    });
}
void Application::run() {
    while (!ogl_window->shouldClose()) {
        // Poll and handle events (inputs, window resize, etc.)
        // You can read the io.WantCaptureMouse, io.WantCaptureKeyboard flags to tell if dear imgui wants to use your
        // inputs.
        // - When io.WantCaptureMouse is true, do not dispatch mouse input data to your main application, or
        // clear/overwrite your copy of the mouse data.
        // - When io.WantCaptureKeyboard is true, do not dispatch keyboard input data to your main application, or
        // clear/overwrite your copy of the keyboard data. Generally you may always pass all inputs to dear imgui, and
        // hide them from your application based on those two flags.
        glfwPollEvents();

        // Start the Dear ImGui frame
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        update(ogl_handle);
        ImGui::Render();
        ogl_window->render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        ImGuiIO &io = ImGui::GetIO();
        if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable) {
            GLFWwindow *backup_current_context = glfwGetCurrentContext();
            ImGui::UpdatePlatformWindows();
            ImGui::RenderPlatformWindowsDefault();
            glfwMakeContextCurrent(backup_current_context);
        }
        glfwSwapBuffers(ogl_window->window());
    }
}

void Application::update(WindowHandle cur_handle) {
    window_map[cur_handle]->update();
    for (auto &handle : ui_graph.succ(cur_handle)) {
        update(handle.first);
    }
    window_map[cur_handle]->end();
}

void Application::destory(WindowHandle cur_handle) {
    window_map[cur_handle]->destroy();
    for (auto &handle : ui_graph.succ(cur_handle)) {
        destory(handle.first);
    }
}

Application::~Application() { destory(); }

void Application::destory() {
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    destory(ogl_handle);
}

} // namespace Vernon
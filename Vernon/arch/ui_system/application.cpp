#include "application.h"
#include "env.h"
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

namespace Vernon {

Application::Application(const std::string name, int width, int height)
    : max_alloc_handle(0), mouse_cursor(40, 40), reload(true), _dpi(1, 1) {
    // root window
    main_window = std::make_shared<MainWindow>(name, width, height);
    element_map[-1] = main_window;
    main_window->setTopApplication(this);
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
    // Setup Platform/Renderer backends
    ImGui_ImplGlfw_InitForOpenGL(main_window->window(), true);
    ImGui_ImplOpenGL3_Init(main_window->glslVersion().c_str());
    // Load Fonts
    // - If no fonts are loaded, dear imgui will use the default font. You can also load multiple fonts and use
    // ImGui::PushFont()/PopFont() to select them.
    // - AddFontFromFileTTF() will return the ImFont* so you can store it if you need to select the font among
    // multiple.
    // - If the file cannot be loaded, the function will return a nullptr. Please handle those errors in your
    // application (e.g. use an assertion, or display an error and quit).
    // - The fonts will be rasterized at a given size (w/ oversampling) and stored into a texture when calling
    // ImFontAtlas::Build()/GetTexDataAsXXXX(), which ImGui_ImplXXXX_NewFrame below will call.
    // - Use '#define IMGUI_ENABLE_FREETYPE' in your imconfig file to use Freetype for higher quality font rendering.
    // - Read 'docs/FONTS.md' for more instructions and details.
    // - Remember that in C/C++ if you want to include a backslash \ in a string literal you need to write a double
    // backslash \\ !
    // - Our Emscripten build process allows embedding fonts to be accessible at runtime from the "fonts/" folder.
    // See Makefile.emscripten for details.
    // io.Fonts->AddFontDefault();
    // io.Fonts->AddFontFromFileTTF("c:\\Windows\\Fonts\\segoeui.ttf", 18.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/DroidSans.ttf", 16.0f);
    io.Fonts->AddFontFromFileTTF((vernon_base_dir + "external/imgui/misc/fonts/DroidSans.ttf").data(), 16.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/Roboto-Medium.ttf", 16.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/Cousine-Regular.ttf", 15.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/Karla-Regular.ttf", 16.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/ProggyClean.ttf", 16.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/ProggyTiny.ttf", 16.0f);
    // ImFont* font = io.Fonts->AddFontFromFileTTF("c:\\Windows\\Fonts\\ArialUni.ttf", 18.0f, nullptr,
    // io.Fonts->GetGlyphRangesJapanese());
    // IM_ASSERT(font != nullptr);
    // Setup Platform/Renderer backends
    // ImGui_ImplGlfw_InitForOpenGL(main_window->window(), true);
    // ImGui_ImplOpenGL3_Init(main_window->glslVersion().c_str());
    assets_manager.init();
}

void Application::setupIniConfig(const IniConfig &ini_config) {
    _ini_config = ini_config;
    ImGuiIO &io = ImGui::GetIO();
    io.IniFilename = _ini_config.ini_path.c_str();
    if (_ini_config.save_rate > 0)
        io.IniSavingRate = _ini_config.save_rate;
}

int Application::width() const { return main_window->width(); }

int Application::height() const { return main_window->height(); }

void RenderText(const ImVec2 &pos, const char *text) {
    ImGui::GetBackgroundDrawList()->AddText(pos, IM_COL32(255, 255, 255, 255), text);
}

void Application::addUILoader(std::function<void()> ui_loader) { ui_elem_loader = ui_loader; }

void Application::run() {
    while (!main_window->shouldClose()) {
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
        // for runtime reload ui
        if (reload && ui_elem_loader) {
            main_window->closeChildren();
            ui_elem_loader();
            reload = false;
        }
        // each loop check closed element
        for (auto &handle : closed_elem) {
            destroy(handle);
        }
        closed_elem.clear();
        // start update ui elements
        mouse_cursor.begin();

        update(main_window->handle());

        ImGui::Render();

        bool first_time = !cur_timestamp.has_value();
        if (!first_time) {
            prev_timestamp = cur_timestamp.value();
        }
        cur_timestamp = std::chrono::high_resolution_clock::now();
        if (!first_time) {
            _fps = (1s / (cur_timestamp.value() - prev_timestamp));
        }
        VernonOpenGLBackend.glClearColor(0.4f, 0.4f, 0.4f, 1.0f);
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        system_graph.execute();

        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        ImGuiIO &io = ImGui::GetIO();
        _dpi.x() = io.DisplayFramebufferScale.x;
        _dpi.y() = io.DisplayFramebufferScale.y;
        if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable) {
            GLFWwindow *backup_current_context = glfwGetCurrentContext();
            ImGui::UpdatePlatformWindows();
            ImGui::RenderPlatformWindowsDefault();
            glfwMakeContextCurrent(backup_current_context);
        }
        glfwSwapBuffers(main_window->window());
    }
}

void Application::update(UIElementHandle cur_handle) {
    if (element_map[cur_handle]->styleSheet().visible) {
        element_map[cur_handle]->pushStyleSheet();
        element_map[cur_handle]->begin();
        // element_map_immutable[cur_handle]->processEvent();
        if (children_element.count(cur_handle)) {
            for (auto &handle : children_element[cur_handle]) {
                update(handle);
            }
        }
        element_map[cur_handle]->end();
        element_map[cur_handle]->popStyleSheet();
    }
}

void Application::destroy(UIElementHandle cur_handle) {
    if (children_element.count(cur_handle)) {
        std::list<UIElementHandle> children = children_element[cur_handle];
        for (auto &handle : children) {
            destroy(handle);
        }
        // children_element[cur_handle].clear();
        children_element.erase(cur_handle);
    }
    element_map[cur_handle]->destroy();
    element_map.erase(cur_handle);
    if (parent_element.count(cur_handle)) {
        UIElementHandle hd = parent_element[cur_handle];
        for (auto it = children_element[hd].begin(); it != children_element[hd].end(); ++it) {
            if (*it == cur_handle) {
                children_element[hd].erase(it);
                break;
            }
        }
        parent_element.erase(cur_handle);
    }
}

Application::~Application() {
    std::cout << "app dtor" << std::endl;
    destroy();
}

void Application::destroy() {
    assets_manager.destroy();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    destroy(main_window->handle());
}

} // namespace Vernon
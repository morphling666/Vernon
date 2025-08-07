#include "gui.h"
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

namespace vernon {

GUI::GUI(std::string name, int width, int height) {
    // root window which handle is -1, default as parent of all elements
    element_map_[-1] = std::make_unique<MainWindow>(std::move(name), width, height);
    MainWindow *main_window = static_cast<MainWindow *>(element_map_[-1].get());
    main_window->attachGUI(this);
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
    assets_manager.init();

    // build cursor here
    buildElement<MouseCursor>(40, 40);
}

MouseCursor &GUI::getCursor() { return *(static_cast<MouseCursor *>(element_map_[0].get())); }

const MainWindow &GUI::mainWindow() const { return *static_cast<const MainWindow *>(element_map_.at(-1).get()); }

void GUI::setupIniConfig(const IniConfig &ini_config) {
    ini_config_ = ini_config;
    ImGuiIO &io = ImGui::GetIO();
    io.IniFilename = ini_config_.ini_path.c_str();
    if (ini_config_.save_rate > 0)
        io.IniSavingRate = ini_config_.save_rate;
}

int GUI::width() const { return mainWindow().width(); }

int GUI::height() const { return mainWindow().height(); }

bool GUI::shouldClose() const { return mainWindow().shouldClose(); }

void GUI::update() {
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

    // each loop check closed element
    for (auto &handle : closed_elem_) {
        destroy(handle);
    }
    closed_elem_.clear();
    // start update ui elements
    update(mainWindow().handle());

    ImGui::Render();

    bool first_time = !cur_timestamp.has_value();
    if (!first_time) {
        prev_timestamp = cur_timestamp.value();
    }
    cur_timestamp = std::chrono::high_resolution_clock::now();
    if (!first_time) {
        fps_ = (1s / (cur_timestamp.value() - prev_timestamp));
    }
    // clear buffer
    VernonOpenGLBackend.glClearColor(0.4f, 0.4f, 0.4f, 1.0f);
    VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

void GUI::postUpdate() {
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    ImGuiIO &io = ImGui::GetIO();
    dpi_.x() = io.DisplayFramebufferScale.x;
    dpi_.y() = io.DisplayFramebufferScale.y;
    if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable) {
        GLFWwindow *backup_current_context = glfwGetCurrentContext();
        ImGui::UpdatePlatformWindows();
        ImGui::RenderPlatformWindowsDefault();
        glfwMakeContextCurrent(backup_current_context);
    }
    glfwSwapBuffers(mainWindow().window());
}

void GUI::run() {
    while (!mainWindow().shouldClose()) {
        update();
        // system_graph.execute();
        postUpdate();
    }
}

void GUI::update(UIElementHandle cur_handle) {
    if (element_map_[cur_handle]->styleSheet().visible) {
        element_map_[cur_handle]->pushStyleSheet();
        element_map_[cur_handle]->begin();
        // element_map_immutable[cur_handle]->processEvent();
        if (children_map_.count(cur_handle)) {
            for (auto &handle : children_map_[cur_handle]) {
                update(handle);
            }
        }
        element_map_[cur_handle]->end();
        element_map_[cur_handle]->popStyleSheet();
    }
}

void GUI::pushClosedElement(UIElementHandle handle) {
    if (handle != -1) {
        // only close central managed elements
        closed_elem_.push_back(handle);
    }
}

void GUI::destroy(UIElementHandle cur_handle) {
    if (children_map_.count(cur_handle)) {
        std::list<UIElementHandle> children = children_map_[cur_handle];
        for (auto &handle : children) {
            destroy(handle);
        }
        // children_element[cur_handle].clear();
        children_map_.erase(cur_handle);
    }
    element_map_[cur_handle]->destroy();
    element_map_.erase(cur_handle);
    if (parent_map_.count(cur_handle)) {
        UIElementHandle hd = parent_map_[cur_handle];
        for (auto it = children_map_[hd].begin(); it != children_map_[hd].end(); ++it) {
            if (*it == cur_handle) {
                children_map_[hd].erase(it);
                break;
            }
        }
        parent_map_.erase(cur_handle);
    }
}

GUI::~GUI() { destroy(); }

void GUI::destroy() {
    assets_manager.destroy();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    destroy(mainWindow().handle());
}

} // namespace vernon
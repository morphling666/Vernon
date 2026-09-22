#include "gui.h"
#include "arch/asset_bootstrap.h"
#include "asset/asset_service.h"
#include "backends/OpenGL/opengl_impl.h"
#include "backends/runtime.h"
#include "editor/module_lib.h"
#include "env.h"
#include "imgui.h"
#include "imgui_impl_opengl3.h"
#include "imgui_impl_sdl3.h"
#include "imgui_internal.h"
#include "logger/logger.h"

#include <SDL3/SDL.h>

namespace vernon {

GUI::GUI(std::string name, int width, int height, const GUIConfig &config) : config_(config) {
    // root window which handle is -1, default as parent of all elements
    element_map_[-1] = std::make_unique<MainWindow>(std::move(name), width, height, config.flags);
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
    ImGui_ImplSDL3_InitForOpenGL(main_window->window(), main_window->glContext());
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
    io.Fonts->AddFontFromFileTTF((vernon_base_dir + "Vernon/external/imgui/misc/fonts/DroidSans.ttf").data(), 16.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/Roboto-Medium.ttf", 16.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/Cousine-Regular.ttf", 15.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/Karla-Regular.ttf", 16.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/ProggyClean.ttf", 16.0f);
    // io.Fonts->AddFontFromFileTTF("../../external/imgui/misc/fonts/ProggyTiny.ttf", 16.0f);
    // ImFont* font = io.Fonts->AddFontFromFileTTF("c:\\Windows\\Fonts\\ArialUni.ttf", 18.0f, nullptr,
    // io.Fonts->GetGlyphRangesJapanese());
    // IM_ASSERT(font != nullptr);
    auto asset_config = createEngineAssetConfig();
    if (!asset_config) {
        VERNON_PANIC("Failed to create engine asset config: {}", asset_config.unwrap_err());
    }
    auto assets_initialized = asset::AssetService::init(std::move(asset_config).unwrap());
    if (!assets_initialized) {
        VERNON_PANIC("Failed to initialize AssetService: {}", assets_initialized.unwrap_err());
    }
    // load builtin module
    ModuleLib::instance().loadBuiltin();

    // build cursor here
    buildElement<MouseCursor>(40, 40);

#ifdef __EMSCRIPTEN__
    // For an Emscripten build we are disabling file-system access, so let's not attempt to do a fopen() of the
    // imgui.ini file. You may manually call LoadIniSettingsFromMemory() to load settings from your own storage.
    io.IniFilename = nullptr;
#else
    io.IniFilename = config_.ini_path.c_str();
#endif
    if (config_.save_rate > 0) {
        io.IniSavingRate = config_.save_rate;
    }
    graphics_initialized_ = true;
}

MouseCursor &GUI::getCursor() { return *(static_cast<MouseCursor *>(element_map_[0].get())); }

const MainWindow &GUI::mainWindow() const { return *static_cast<const MainWindow *>(element_map_.at(-1).get()); }

int GUI::width() const { return mainWindow().width(); }

int GUI::height() const { return mainWindow().height(); }

bool GUI::shouldClose() const { return done_; }

bool GUI::processEvent(const void *raw_event) {
    // Poll and handle events (inputs, window resize, etc.)
    // You can read the io.WantCaptureMouse, io.WantCaptureKeyboard flags to tell if dear imgui wants to use your
    // inputs.
    // - When io.WantCaptureMouse is true, do not dispatch mouse input data to your main application, or clear/overwrite
    // your copy of the mouse data.
    // - When io.WantCaptureKeyboard is true, do not dispatch keyboard input data to your main application, or
    // clear/overwrite your copy of the keyboard data. Generally you may always pass all inputs to dear imgui, and hide
    // them from your application based on those two flags. [If using SDL_MAIN_USE_CALLBACKS: call
    // ImGui_ImplSDL3_ProcessEvent() from your SDL_AppEvent() function]
    const auto *event = static_cast<const SDL_Event *>(raw_event);
    ImGui_ImplSDL3_ProcessEvent(event);
    if (event->type == SDL_EVENT_QUIT) {
        done_ = true;
    }
    if (event->type == SDL_EVENT_WINDOW_CLOSE_REQUESTED &&
        event->window.windowID == SDL_GetWindowID(mainWindow().window())) {
        done_ = true;
    }
    return done_;
}

void GUI::update() {
    // Poll and handle events (inputs, window resize, etc.)
    // You can read the io.WantCaptureMouse, io.WantCaptureKeyboard flags to tell if dear imgui wants to use your
    // inputs.
    // - When io.WantCaptureMouse is true, do not dispatch mouse input data to your main application, or clear/overwrite
    // your copy of the mouse data.
    // - When io.WantCaptureKeyboard is true, do not dispatch keyboard input data to your main application, or
    // clear/overwrite your copy of the keyboard data. Generally you may always pass all inputs to dear imgui, and hide
    // them from your application based on those two flags. [If using SDL_MAIN_USE_CALLBACKS: call
    // ImGui_ImplSDL3_ProcessEvent() from your SDL_AppEvent() function]
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
        processEvent(&event);
    }

    // [If using SDL_MAIN_USE_CALLBACKS: all code below would likely be your SDL_AppIterate() function]
    if (SDL_GetWindowFlags(mainWindow().window()) & SDL_WINDOW_MINIMIZED) {
        SDL_Delay(10);
        return;
    }

    // Start the Dear ImGui frame
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplSDL3_NewFrame();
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
    glClearColor(0.4f, 0.4f, 0.4f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

void GUI::postUpdate() {
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    ImGuiIO &io = ImGui::GetIO();
    dpi_.x() = io.DisplayFramebufferScale.x;
    dpi_.y() = io.DisplayFramebufferScale.y;
    // Update and Render additional Platform Windows
    // (Platform functions may change the current OpenGL context, so we save/restore it to make it easier to paste this
    // code elsewhere.
    //  For this specific demo app we could also call SDL_GL_MakeCurrent(window, gl_context) directly)
    if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable) {
        SDL_Window *backup_current_window = SDL_GL_GetCurrentWindow();
        SDL_GLContext backup_current_context = SDL_GL_GetCurrentContext();
        ImGui::UpdatePlatformWindows();
        ImGui::RenderPlatformWindowsDefault();
        SDL_GL_MakeCurrent(backup_current_window, backup_current_context);
    }

    SDL_GL_SwapWindow(mainWindow().window());
    backend::Runtime::flush();
}

void GUI::update(UIElementHandle cur_handle) {
    if (element_map_[cur_handle]->styleSheet().visible) {
        element_map_[cur_handle]->pushStyleSheet();
        if (element_map_[cur_handle]->begin()) {
            auto iter = children_map_.find(cur_handle);
            if (iter != children_map_.end()) {
                for (const auto &handle : iter->second) {
                    update(handle);
                }
            }
            element_map_[cur_handle]->end();
        }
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
    if (window_destroyed_) {
        return;
    }
    // Cleanup
    // [If using SDL_MAIN_USE_CALLBACKS: all code below would likely be your SDL_AppQuit() function]
    if (graphics_initialized_) {
        asset::AssetService::destroy();
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplSDL3_Shutdown();
        ImGui::DestroyContext();
        graphics_initialized_ = false;
    }
    destroy(mainWindow().handle());
    window_destroyed_ = true;
}

} // namespace vernon

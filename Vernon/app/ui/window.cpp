#include "app/ui/window.h"
#include "backends/OpenGL/opengl_bootstrap.h"
#include "backends/runtime.h"
#include "utils/log.h"

#include <SDL3/SDL.h>

#include <array>

namespace vernon {

MainWindow::MainWindow(const std::string &name, int width, int height, GUIDisplayFlags flags) {
    // Setup SDL
    // [If using SDL_MAIN_USE_CALLBACKS: all code below until the main loop starts would likely be your SDL_AppInit()
    // function]
    if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMEPAD)) {
        VERNON_PANIC("Error: SDL_Init(): {}", SDL_GetError());
        return;
    }
    const backend::DeviceBackend device_backend = backend::devicePreference().backend;
    const bool opengl = device_backend == backend::DeviceBackend::OpenGL;
    // A Vulkan device presents through a surface it creates over the native window, so the window has no context.
    SDL_WindowFlags window_flags = SDL_WINDOW_HIDDEN | SDL_WINDOW_HIGH_PIXEL_DENSITY;
    if (flags & SDL_WINDOW_RESIZABLE) {
        window_flags |= SDL_WINDOW_RESIZABLE;
    }
    if (flags & SDL_WINDOW_BORDERLESS) {
        window_flags |= SDL_WINDOW_BORDERLESS;
    }
    if (opengl) {
        setOpenGLAttributes();
        window_flags |= SDL_WINDOW_OPENGL;
    }
    const float main_scale = SDL_GetDisplayContentScale(SDL_GetPrimaryDisplay());
    window_ = SDL_CreateWindow(name.c_str(), (int)(width * main_scale), (int)(height * main_scale), window_flags);
    if (window_ == nullptr) {
        VERNON_PANIC("Error: SDL_CreateWindow(): {}", SDL_GetError());
        return;
    }
    if (flags & FullScreen) {
        SDL_SetWindowFullscreen(window_, true);
    }
    if (opengl) {
        createOpenGLContext();
    }
    SDL_SetWindowPosition(window_, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED);
    SDL_ShowWindow(window_);

    auto initialized = backend::Runtime::initialize(device_backend);
    if (!initialized) {
        VERNON_PANIC("Failed to initialize graphics runtime: {}", initialized.unwrap_err());
        return;
    }
    owns_graphics_runtime_ = true;
}

void MainWindow::setOpenGLAttributes() {
    // before create window, we cannot safely get version, at least 3.3 as window hint
    OpenGLVersionInfo info{330, 330, 3, 3};
    // Decide GL+GLSL versions
#if defined(IMGUI_IMPL_OPENGL_ES2)
    // GL ES 2.0 + GLSL 100 (WebGL 1.0)
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, 0);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 2);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
#elif defined(IMGUI_IMPL_OPENGL_ES3)
    // before create window, we cannot safely get version, at least 3.3 as window hint
    info = OpenGLVersionInfo{300, 300, 3, 0};
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, 0);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
#elif defined(__APPLE__)
    // GL 3.3 Core + GLSL 330
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, SDL_GL_CONTEXT_FORWARD_COMPATIBLE_FLAG); // Always required on Mac
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, info.major);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, info.minor);
#else
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, 0);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
#endif

    // Create window with graphics context
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
    SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 8);
}

void MainWindow::createOpenGLContext() {
#if defined(IMGUI_IMPL_OPENGL_ES2) || defined(IMGUI_IMPL_OPENGL_ES3) || defined(__APPLE__)
    gl_context_ = SDL_GL_CreateContext(window_);
#else
    // Drivers such as NVIDIA's create exactly the core version requested, so the newest is asked for first: the frame
    // graph's high tier needs the compute shaders of 4.3.
    constexpr std::array<backend::ApiVersion, 5> core_versions{{{4, 6}, {4, 5}, {4, 4}, {4, 3}, {3, 3}}};
    const Option<backend::ApiVersion> &max_version = backend::devicePreference().max_version;
    for (const backend::ApiVersion &version : core_versions) {
        if (max_version && !(version <= *max_version)) {
            continue;
        }
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, static_cast<int>(version.major));
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, static_cast<int>(version.minor));
        gl_context_ = SDL_GL_CreateContext(window_);
        if (gl_context_ != nullptr) {
            break;
        }
    }
#endif
    if (gl_context_ == nullptr) {
        VERNON_PANIC("Error: SDL_GL_CreateContext(): {}", SDL_GetError());
        return;
    }

#if defined(IMGUI_IMPL_OPENGL_ES2) || defined(IMGUI_IMPL_OPENGL_ES3)
    if (!gladLoadGLES2(SDL_GL_GetProcAddress)) {
        VERNON_PANIC("Failed to init GLAD");
        return;
    }
#else
    // Load GL function pointers
    if (!gladLoadGL(SDL_GL_GetProcAddress)) {
        VERNON_PANIC("Failed to init GLAD");
        return;
    }
#endif

    SDL_GL_MakeCurrent(window_, gl_context_);
}

MainWindow::~MainWindow() { destroy(); }

int MainWindow::width() const {
    int width = 0;
    SDL_GetWindowSize(window_, &width, nullptr);
    return width;
}

int MainWindow::height() const {
    int height = 0;
    SDL_GetWindowSize(window_, nullptr, &height);
    return height;
}

void MainWindow::destroy() {
    if (window_ == nullptr) {
        return;
    }
    if (owns_graphics_runtime_) {
        backend::Runtime::shutdown();
        owns_graphics_runtime_ = false;
    }
    if (gl_context_ != nullptr) {
        SDL_GL_DestroyContext(gl_context_);
    }
    SDL_DestroyWindow(window_);
    gl_context_ = nullptr;
    window_ = nullptr;
    SDL_Quit();
}

} // namespace vernon

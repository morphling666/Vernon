#include "app/ui/window.h"
#include "backends/runtime.h"
#include "utils/log.h"

#include <SDL3/SDL.h>

namespace vernon {

MainWindow::MainWindow(const std::string &name, int width, int height, GUIDisplayFlags flags) {
    if (!backend::Runtime::initialized()) {
        VERNON_PANIC("A window presents on the graphics device, which the process has not created");
        return;
    }
    if (!SDL_InitSubSystem(SDL_INIT_VIDEO | SDL_INIT_GAMEPAD)) {
        VERNON_PANIC("Error: SDL_InitSubSystem(): {}", SDL_GetError());
        return;
    }
    // An OpenGL device presents through its own context, made current on each window; any other device creates a
    // surface over the native window, which then has no context.
    gl_context_ = backend::Runtime::openGLContext();
    SDL_WindowFlags window_flags = SDL_WINDOW_HIDDEN | SDL_WINDOW_HIGH_PIXEL_DENSITY;
    if (flags & SDL_WINDOW_RESIZABLE) {
        window_flags |= SDL_WINDOW_RESIZABLE;
    }
    if (flags & SDL_WINDOW_BORDERLESS) {
        window_flags |= SDL_WINDOW_BORDERLESS;
    }
    if (gl_context_ != nullptr) {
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
    if (gl_context_ != nullptr) {
        SDL_GL_MakeCurrent(window_, gl_context_);
    }
    SDL_SetWindowPosition(window_, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED);
    SDL_ShowWindow(window_);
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
    SDL_DestroyWindow(window_);
    gl_context_ = nullptr;
    window_ = nullptr;
    SDL_QuitSubSystem(SDL_INIT_VIDEO | SDL_INIT_GAMEPAD);
}

} // namespace vernon

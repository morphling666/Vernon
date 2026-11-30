#ifndef VERNON_WINDOW_H
#define VERNON_WINDOW_H

#include "utils/types.h"

#include <string>

struct SDL_Window;
struct SDL_GLContextState;

namespace vernon {

enum GUIDisplayFlags_ : u64 { Resizable = 0x020UL, FullScreen = 0x001UL, Borderless = 0x0010UL };
using GUIDisplayFlags = u64;

/// The application's SDL window, which presents on the process's graphics device (`backend::Runtime`), created before
/// it; `destroy`, or the destructor, releases it.
class MainWindow {
public:
    MainWindow(const std::string &name, int width, int height, GUIDisplayFlags flags);
    MainWindow(const MainWindow &) = delete;
    MainWindow &operator=(const MainWindow &) = delete;
    ~MainWindow();

    SDL_Window *window() const { return window_; }
    /// The OpenGL device's context, which the window presents with; null for any other device.
    SDL_GLContextState *glContext() const { return gl_context_; }
    /// The window's size in the units of positions.
    int width() const;
    int height() const;

    void destroy();

private:
    SDL_Window *window_{nullptr};
    SDL_GLContextState *gl_context_{nullptr};
};

} // namespace vernon

#endif

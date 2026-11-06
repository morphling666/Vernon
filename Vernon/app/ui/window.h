#ifndef VERNON_WINDOW_H
#define VERNON_WINDOW_H

#include "utils/types.h"

#include <string>

struct SDL_Window;
struct SDL_GLContextState;

namespace vernon {

enum GUIDisplayFlags_ : u64 { Resizable = 0x020UL, FullScreen = 0x001UL, Borderless = 0x0010UL };
using GUIDisplayFlags = u64;

/// The application's SDL window, the graphics runtime it initializes for the preferred device backend, and on OpenGL
/// the context the device uses; `destroy`, or the destructor, releases them.
class MainWindow {
public:
    MainWindow(const std::string &name, int width, int height, GUIDisplayFlags flags);
    MainWindow(const MainWindow &) = delete;
    MainWindow &operator=(const MainWindow &) = delete;
    ~MainWindow();

    SDL_Window *window() const { return window_; }
    /// Null unless the device backend is OpenGL.
    SDL_GLContextState *glContext() const { return gl_context_; }
    /// The window's size in the units of positions.
    int width() const;
    int height() const;

    void destroy();

private:
    static void setOpenGLAttributes();
    void createOpenGLContext();

    SDL_Window *window_{nullptr};
    SDL_GLContextState *gl_context_{nullptr};
    bool owns_graphics_runtime_{false};
};

} // namespace vernon

#endif

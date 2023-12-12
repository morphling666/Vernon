#ifndef VERNON_APPLICATION_H
#define VERNON_APPLICATION_H

#include "window.h"
#include <thread>
#include <unordered_set>
namespace Vernon {

class Application {
public:
    Application();
    template <typename T, typename... Args> WindowHandle buildWindow(WindowHandle parent_handle, Args &&...args) {
        WindowHandle handle = allocateHandle();
        window_map[handle] = std::make_shared<T>(std::forward<Args>(args)...);
        window_map[handle]->setTopApplication(this);
        window_map[handle]->setHanlde(handle);
        used_handle.insert(handle);
        if (parent_handle != -1) {
            children_window[parent_handle].emplace_back(handle);
            parent_window[handle] = parent_handle;
            // window_sequence[parent_handle].emplace_back(handle);
        }
        return handle;
    }
    template <typename T> std::shared_ptr<T> getWindow(WindowHandle handle) {
        if (window_map.count(handle))
            return std::dynamic_pointer_cast<T>(window_map[handle]);
        return nullptr;
    }
    Window *parent(WindowHandle handle) {
        if (!parent_window.count(handle))
            return nullptr;
        return window_map[parent_window[handle]].get();
    }
    std::vector<Window *> chilren(WindowHandle handle) {
        std::vector<Window *> child;
        for (auto &node : children_window[handle]) {
            child.emplace_back(window_map[node].get());
        }
        return std::move(child);
    }
    void destroy(WindowHandle cur_handle, bool detroy_self = true);
    void finalize(WindowHandle gl_handle);
    void run();
    ~Application();

protected:
    void update(WindowHandle cur_handle);
    void destroy();
    WindowHandle allocateHandle();
    std::unordered_set<WindowHandle> used_handle;
    // children window of one window
    std::unordered_map<WindowHandle, std::list<WindowHandle>> children_window;
    // parent window of one window
    std::unordered_map<WindowHandle, WindowHandle> parent_window;
    std::unordered_map<WindowHandle, std::shared_ptr<Window>> window_map;
    Vernon::OpenGLWindow *ogl_window;
    WindowHandle ogl_handle;
};

} // namespace Vernon

#endif
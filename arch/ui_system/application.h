#ifndef VERNON_APPLICATION_H
#define VERNON_APPLICATION_H

#include "utils/graph.h"
#include "window.h"
#include <unordered_set>

namespace Vernon {

class Application {
public:
    Application();
    template <typename T, typename... Args> WindowHandle buildWindow(WindowHandle parent, Args &&...args) {
        WindowHandle handle = allocateHandle();
        window_map[handle] = std::make_shared<T>(std::forward<Args>(args)...);
        used_handle.insert(handle);
        ui_graph.addNode(handle);
        if (parent != -1) {
            ui_graph.addEdge(parent, handle);
        }
        return handle;
    }
    std::shared_ptr<Window> getWindow(WindowHandle handle) {
        if (window_map.count(handle))
            return window_map[handle];
        return nullptr;
    }
    void finalize(WindowHandle gl_handle);
    void run();
    ~Application();

protected:
    void update(WindowHandle cur_handle);
    void destory(WindowHandle cur_handle);
    void destory();
    WindowHandle allocateHandle();
    std::unordered_set<WindowHandle> used_handle;
    std::unordered_map<WindowHandle, std::shared_ptr<Window>> window_map;
    Vernon::OpenGLWindow *ogl_window;
    WindowHandle ogl_handle;
    Utils::DirectedGraph<WindowHandle> ui_graph;
};

} // namespace Vernon

#endif
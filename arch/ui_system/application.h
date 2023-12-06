#ifndef VERNON_APPLICATION_H
#define VERNON_APPLICATION_H

#include "utils/graph.h"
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
        ui_graph.addNode(handle);
        if (parent_handle != -1) {
            ui_graph.addEdge(parent_handle, handle);
            window_sequence[parent_handle].emplace_back(handle);
        }
        return handle;
    }
    template <typename T> std::shared_ptr<T> getWindow(WindowHandle handle) {
        if (window_map.count(handle))
            return std::dynamic_pointer_cast<T>(window_map[handle]);
        return nullptr;
    }
    Window *parent(WindowHandle handle) {
        if (!ui_graph.pred(handle).size())
            return nullptr;
        return window_map[ui_graph.pred(handle).begin()->first].get();
    }
    std::vector<Window *> chilren(WindowHandle handle) {
        std::vector<Window *> child;
        for (auto &node : ui_graph.succ(handle)) {
            child.emplace_back(window_map[node.first].get());
        }
        return child;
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
    std::unordered_map<WindowHandle, std::list<WindowHandle>> window_sequence;
    std::unordered_map<WindowHandle, std::shared_ptr<Window>> window_map;
    Vernon::OpenGLWindow *ogl_window;
    WindowHandle ogl_handle;
    Utils::DirectedGraph<WindowHandle> ui_graph;
};

} // namespace Vernon

#endif
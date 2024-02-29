#ifndef VERNON_APPLICATION_H
#define VERNON_APPLICATION_H

#include "window.h"

#include <thread>
#include <unordered_set>
namespace Vernon {

class Application {
public:
    Application(const std::string name, int width, int height);
    UIElementHandle buildElement(const std::shared_ptr<UIElement> &element, UIElementHandle parent_handle = -1) {
        UIElementHandle handle = max_alloc_handle++;
        element_map[handle] = element;
        element_map[handle]->setTopApplication(this);
        element_map[handle]->handle() = handle;
        // if (parent_handle != -1) {
        //     children_element[parent_handle].emplace_back(handle);
        //     parent_element[handle] = parent_handle;
        // }
        children_element[parent_handle].emplace_back(handle);
        parent_element[handle] = parent_handle;
        return handle;
    }
    void buildDependency(UIElementHandle handle, UIElementHandle parent_handle) {
        if (element_map.count(handle) && element_map.count(parent_handle)) {
            int old_parent = parent_element[handle];
            // no need to add dependency
            if (old_parent == parent_handle)
                return;
            std::list<UIElementHandle> &chld = children_element[old_parent];
            for (auto it = chld.begin(); it != chld.end(); ++it) {
                if (*it == handle) {
                    it = chld.erase(it);
                    break;
                }
            }
            children_element[parent_handle].emplace_back(handle);
            parent_element[handle] = parent_handle;
        }
    }
    template <typename T> std::shared_ptr<T> getElement(UIElementHandle handle) {
        if (element_map.count(handle))
            return std::dynamic_pointer_cast<T>(element_map[handle]);
        return nullptr;
    }
    UIElement *parent(UIElementHandle handle) {
        if (!parent_element.count(handle))
            return nullptr;
        return element_map[parent_element[handle]].get();
    }
    std::vector<UIElement *> chilren(UIElementHandle handle) {
        std::vector<UIElement *> child;
        for (auto &node : children_element[handle]) {
            child.emplace_back(element_map[node].get());
        }
        return child;
    }
    void destroy(UIElementHandle cur_handle, bool detroy_self = true);
    void finalize(UIElementHandle gl_handle);
    void run();
    virtual ~Application();

protected:
    void update(UIElementHandle cur_handle);
    void destroy();

    // Utils::TreeSystem<UIElement> tree_system;
    UIElementHandle max_alloc_handle;
    // children window of one window
    std::unordered_map<UIElementHandle, std::list<UIElementHandle>> children_element;
    // parent window of one window
    std::unordered_map<UIElementHandle, UIElementHandle> parent_element;
    std::unordered_map<UIElementHandle, std::shared_ptr<UIElement>> element_map;

    std::shared_ptr<MainWindow> main_window;
};

} // namespace Vernon

#endif
#ifndef VERNON_APPLICATION_H
#define VERNON_APPLICATION_H

#include "button.h"
#include "cursor.h"
#include "menu_bar.h"
#include "text.h"
#include "tree_view.h"
#include "window.h"

#include <thread>
#include <unordered_set>
namespace Vernon {

struct IniConfig {
    std::string ini_path;
    float save_rate = -1;
};

class Application {
public:
    friend class UIElement;
    friend class Window;
    friend class MainWindow;
    friend class Widget;
    friend class Button;
    friend class Text;
    friend class DockSpace;
    friend class TreeView;
    friend class TreeNode;
    friend class MenuBar;
    Application(const std::string name, int width, int height);
    void addUILoader(std::function<void()> ui_loader);
    void reloadToggle() { reload = ~reload; }
    /// \brief specific the .ini file path and saving rate, ensure call this function before void run().
    void setupIniConfig(const IniConfig &ini_config);
    /// \brief if window_handle equal to -1, it build dock space on main glfw window
    UIElementHandle buildDockSpace(UIElementHandle window_handle = -1) {
        return buildElement(std::make_shared<DockSpace>());
    }
    /// \brief if dock_id equal to -1, that means window will not dock
    UIElementHandle buildWindow(const std::shared_ptr<Window> &window, UIElementHandle dock_id = -1) {
        return buildElement(window, dock_id);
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
    const Eigen::Vector2f &dpi() const { return _dpi; }
    int width() const;
    int height() const;
    void addPresentSystem(std::function<void()> present_func) { present_pass = present_func; }
    void run();
    void destroy(UIElementHandle cur_handle);
    void update(UIElementHandle cur_handle);
    void destroy();
    virtual ~Application();

    MouseCursor mouse_cursor;

private:
    void push_closed_element(UIElementHandle handle) { closed_elem.push_back(handle); }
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

    // Utils::TreeSystem<UIElement> tree_system;
    UIElementHandle max_alloc_handle;
    // children window of one window
    std::unordered_map<UIElementHandle, std::list<UIElementHandle>> children_element;
    // parent window of one window
    std::unordered_map<UIElementHandle, UIElementHandle> parent_element;
    std::unordered_map<UIElementHandle, std::shared_ptr<UIElement>> element_map;

    std::unordered_map<UIElementHandle, std::shared_ptr<UIElement>> element_map_immutable;
    std::unordered_map<UIElementHandle, std::list<UIElementHandle>> children_element_immutable;

    std::shared_ptr<MainWindow> main_window;
    // closed element vector
    std::vector<UIElementHandle> closed_elem;
    std::function<void()> ui_elem_loader;
    std::function<void()> present_pass;
    std::atomic<bool> reload;
    Eigen::Vector2f _dpi;
    IniConfig _ini_config;
};

} // namespace Vernon

#endif
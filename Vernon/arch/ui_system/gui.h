#ifndef VERNON_GUI_H
#define VERNON_GUI_H

#include "button.h"
#include "cursor.h"
#include "menu_bar.h"
#include "text.h"
#include "tree_view.h"
#include "ui_renderer.h"
#include "window.h"

namespace vernon {

struct GUIConfig {
    GUIDisplayFlags flags{Resizable};
    // .ini file path
    std::string ini_path;
    // saving rate
    float save_rate = -1;
    // whether the main window waits for the display's refresh to present
    bool vsync = true;
};

class GUI {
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
    GUI(std::string name, int width, int height, const GUIConfig &config = GUIConfig());
    DELETE_ALL(GUI)

    /// \brief if window_handle equal to -1, it build dock space on main glfw window
    DockSpace *buildDockSpace(UIElementHandle window_handle = -1) { return buildElement<DockSpace>(); }

    MouseCursor &getCursor();

    const MainWindow &mainWindow() const;

    /// \brief centralized call to build ui elements
    template <typename T, typename... Args> T *buildElement(Args &&...args) {
        UIElementHandle handle = max_alloc_handle_++;
        element_map_[handle] = std::make_unique<T>(std::forward<Args>(args)...);
        element_map_[handle]->handle() = handle;
        // default dependency
        buildDependency(handle, -1);
        element_map_[handle]->attachGUI(this);
        return static_cast<T *>(element_map_[handle].get());
    }
    void removeElement(UIElement *elem) {
        if (elem->handle() == -1) {
            // do nothing if wild element
            return;
        }
        destroy(elem->handle());
    }
    void addChild(UIElement *parent, UIElement *child) { buildDependency(child->handle(), parent->handle()); }

    void buildDependency(UIElementHandle handle, UIElementHandle parent_handle) {
        if (element_map_.count(handle) && element_map_.count(parent_handle)) {
            int old_parent = parent_map_[handle];
            // no need to add dependency
            if (old_parent == parent_handle)
                return;
            std::list<UIElementHandle> &chld = children_map_[old_parent];
            for (auto it = chld.begin(); it != chld.end(); ++it) {
                if (*it == handle) {
                    it = chld.erase(it);
                    break;
                }
            }
            children_map_[parent_handle].emplace_back(handle);
            parent_map_[handle] = parent_handle;
        }
    }

    UIElement *getElement(UIElementHandle handle) {
        auto iter = element_map_.find(handle);
        if (iter != element_map_.end()) {
            return iter->second.get();
        }
        return nullptr;
    }

    UIElement *parent(UIElementHandle handle) {
        if (!parent_map_.count(handle))
            return nullptr;
        return element_map_[parent_map_[handle]].get();
    }
    std::vector<UIElement *> chilren(UIElementHandle handle) {
        std::vector<UIElement *> child;
        for (auto &node : children_map_[handle]) {
            child.emplace_back(element_map_[node].get());
        }
        return child;
    }
    const Eigen::Vector2f &dpi() const { return dpi_; }
    int width() const;
    int height() const;
    auto fps() const { return fps_; }

    void destroy(UIElementHandle cur_handle);
    void update(UIElementHandle cur_handle);
    void destroy();

    bool shouldClose() const;
    bool processEvent(const void *raw_event);
    void update();
    void postUpdate();
    /// `reader` receives the image of the next frame `postUpdate` draws into `viewport`'s window, top row first.
    void captureNextFrame(ImGuiID viewport, UiRenderer::FrameReader reader) {
        renderer_->captureNextFrame(viewport, std::move(reader));
    }

    ~GUI();

private:
    void pushClosedElement(UIElementHandle handle);

    UIElementHandle max_alloc_handle_{0};

    std::unordered_map<UIElementHandle, std::unique_ptr<UIElement>> element_map_;

    // children window of one window
    std::unordered_map<UIElementHandle, std::list<UIElementHandle>> children_map_;

    // parent window of one window
    std::unordered_map<UIElementHandle, UIElementHandle> parent_map_;

    // closed element vector
    std::vector<UIElementHandle> closed_elem_;

    Eigen::Vector2f dpi_{Eigen::Vector2f::Ones()};
    GUIConfig config_;
    std::unique_ptr<UiRenderer> renderer_;
    std::chrono::time_point<std::chrono::high_resolution_clock> prev_timestamp;
    std::optional<std::chrono::time_point<std::chrono::high_resolution_clock>> cur_timestamp;
    long long fps_{0};
    bool done_{false};
    bool graphics_initialized_{false};
    bool window_destroyed_{false};
    /// The last update began an ImGui frame, which is false while the main window is minimized.
    bool frame_started_{false};
};

} // namespace vernon

#endif
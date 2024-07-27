#ifndef VERNON_WIDGET_H
#define VERNON_WIDGET_H

#include "style_sheet.h"
#include "utils/event.h"

#include <any>
#include <eigen3/Eigen/Eigen>
#include <functional>
#include <queue>
#include <string>
#include <unordered_set>
#include <vector>

namespace Vernon {

class Application;
typedef int UIElementHandle;

struct MouseDragEvent {
    void sendPayload(const std::string &name, void *data, size_t size) const;
};

struct MouseDropEvent {
    void *recievePayload(const std::string &name) const;
};

struct ResizeEvent {
    Eigen::Vector2f old_size;
    Eigen::Vector2f new_size;
};

class UIElement;

struct PaintEvent {
    UIElement *element;
};

struct MouseEvent;
struct KeyboardEvent;
struct WheelEvent;

class UIElement : public Utils::EventBundle {
public:
    UIElement();
    int width() const;
    int height() const;

    UIElementHandle &handle() { return _handle; }
    const UIElementHandle &handle() const { return _handle; }
    const Eigen::Vector2f &globalPosition() const { return global_pos; }
    const Eigen::Vector2f &localPosition() const { return local_pos; }
    const Eigen::Vector2f &size() const { return _size; }
    void setTopApplication(Application *app) { top_application = app; }
    Application *topApplication() { return top_application; }
    /// style sheet
    StyleSheet &styleSheet() { return style_sheet; }

    void addMouseEventHandler(std::function<void(const MouseEvent &)> handler);
    void addKeyboardEventHandler(std::function<void(const KeyboardEvent &)> handler);
    void addWheelEventHandler(std::function<void(const WheelEvent &)> handler);

    virtual void pushStyleSheet();
    virtual void popStyleSheet() {}
    virtual void begin() {}
    virtual void updateElementPos();
    virtual void updateElementSize();
    virtual void end() {}
    virtual void close();
    virtual void destroy() {}
    virtual ~UIElement();

protected:
    Application *top_application;
    UIElementHandle _handle;
    StyleSheet style_sheet;

    Eigen::Vector2f _size;
    Eigen::Vector2f global_pos;
    Eigen::Vector2f local_pos;
};

class UIElementLibraray {
public:
    UIElementLibraray();
    template <typename T> void registerUIElement(const std::string &name) {
        ui_ctors[name] = []() -> void * { return new T{}; };
    }
    template <typename T> std::shared_ptr<T> createUIElement(const std::string &name) {
        if (ui_ctors.count(name)) {
            return std::shared_ptr<T>(ui_ctors[name]());
        }
        return nullptr;
    }

private:
    std::unordered_map<std::string, std::function<void *()>> ui_ctors;
};

} // namespace Vernon

#endif
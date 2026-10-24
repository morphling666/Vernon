#ifndef VERNON_WIDGET_H
#define VERNON_WIDGET_H

#include "style_sheet.h"
#include "utils/common.hpp"
#include "utils/event.h"
#include "utils/option.hpp"

#include <Eigen/Eigen>
#include <functional>
#include <queue>
#include <string>
#include <unordered_set>
#include <vector>

namespace vernon {

class GUI;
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

class UIElement : public utils::EventBundle {
public:
    int width() const;
    int height() const;
    UIElementHandle &handle() { return handle_; }
    const UIElementHandle &handle() const { return handle_; }
    const Eigen::Vector2f &globalPosition() const { return global_pos_; }
    const Eigen::Vector2f &localPosition() const { return local_pos_; }
    const Eigen::Vector2f &size() const { return size_; }
    virtual void attachGUI(GUI *gui) { gui_ = gui; }
    void addChild(UIElement *child);
    /// style sheet
    const StyleSheet &styleSheet() const { return style_sheet_; }
    void setStyleSheet(const StyleSheet &style_sheet);

    VisualEffect &visual();

    void addMouseEventHandler(std::function<void(const MouseEvent &)> handler);
    void addKeyboardEventHandler(std::function<void(const KeyboardEvent &)> handler);
    void addWheelEventHandler(std::function<void(const WheelEvent &)> handler);

    void closeChildren();

    virtual void pushStyleSheet();
    virtual void popStyleSheet() {}
    virtual bool begin() { return true; }
    virtual void updateElementPos();
    virtual void updateElementSize();
    virtual void end() {}
    virtual void close();
    virtual void destroy() {}
    virtual ~UIElement();

protected:
    UIElement();

    GUI *gui_{nullptr};
    UIElementHandle handle_{-1};
    StyleSheet style_sheet_;
    VisualEffect visual_;

    Eigen::Vector2f size_;
    Eigen::Vector2f global_pos_;
    Eigen::Vector2f local_pos_;
};

} // namespace vernon

#endif

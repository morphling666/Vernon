#ifndef VERNON_WIDGET_H
#define VERNON_WIDGET_H

#include "style_sheet.h"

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

template <typename EventType> class UIElementEventProcessor {
public:
    static UIElementEventProcessor &instance() {
        static UIElementEventProcessor stg;
        return stg;
    }
    void addEventHandler(UIElement *elem, std::function<void(const EventType &)> handler) {
        elem_event_handler[elem] = handler;
    }
    void addEventTarget(UIElement *elem, UIElement *target) { elem_event_targets[elem].insert(target); }
    const std::unordered_set<UIElement *> &eventTargets(UIElement *elem) const { return elem_event_targets.at(elem); }
    void processEvent(UIElement *elem, const EventType &event) {
        if (elem_event_handler.count(elem))
            elem_event_handler[elem](event);
    }

private:
    UIElementEventProcessor() {}
    ~UIElementEventProcessor() {}
    std::unordered_map<UIElement *, std::function<void(const EventType &)>> elem_event_handler;
    std::unordered_map<UIElement *, std::unordered_set<UIElement *>> elem_event_targets;
};

struct MouseEvent;
struct KeyboardEvent;
struct WheelEvent;

class UIElement {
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
    bool isInit() const;
    template <typename EventType> void addEventHandler(std::function<void(const EventType &)> handler) {
        UIElementEventProcessor<EventType>::instance().addEventHandler(this, handler);
    }
    template <typename EventType> void connect(UIElement *target, std::function<void(const EventType &)> handler) {
        UIElementEventProcessor<EventType>::instance().addEventTarget(this, target);
        addEventHandler<EventType>([this](const EventType &event) {
            for (auto &it : UIElementEventProcessor<EventType>::instance().eventTargets(this))
                emit<EventType>(it, event);
        });
        target->addEventHandler(handler);
    }
    void addMouseEventHandler(std::function<void(const MouseEvent &)> handler);
    void addKeyboardEventHandler(std::function<void(const KeyboardEvent &)> handler);
    void addWheelEventHandler(std::function<void(const WheelEvent &)> handler);
    template <typename EventType> void emit(const EventType &event) {
        UIElementEventProcessor<EventType>::instance().processEvent(this, event);
    }
    template <typename EventType> void emit(UIElement *target, const EventType &event) {
        UIElementEventProcessor<EventType>::instance().processEvent(target, event);
    }
    template <typename EventType> void processEvent(const EventType &event) {
        UIElementEventProcessor<EventType>::instance().processEvent(this, event);
    }
    virtual void applyDefaultEventHandler() {}
    virtual void pushStyleSheet();
    virtual void popStyleSheet() {}
    virtual void begin() {}
    virtual void updateElementPos();
    virtual void updateElementSize();
    virtual void end() {}
    virtual void close();
    virtual void destroy() {}
    virtual ~UIElement() {}
    // std::function<void(Painter)>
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
    // static UIElementLibraray &instance() {
    //     static UIElementLibraray lib;
    //     return lib;
    // }
    UIElementLibraray();
    void registerUIElement(const std::string &name, std::function<void *()> ui_ctor) { ui_ctors[name] = ui_ctor; }
    template <typename T> T *createUIElement(const std::string &name) {
        if (ui_ctors.count(name)) {
            return dynamic_cast<T *>(ui_ctors[name]());
        }
        return nullptr;
    }
    template <typename Func> void forEach(Func &&func) {
        for (auto it = ui_ctors.begin(); it != ui_ctors.end(); ++it) {
            std::forward<Func>(func)(it->first);
        }
    }

private:
    std::unordered_map<std::string, std::function<void *()>> ui_ctors;
};

} // namespace Vernon

#endif
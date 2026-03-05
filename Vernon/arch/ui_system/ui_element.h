#ifndef VERNON_WIDGET_H
#define VERNON_WIDGET_H

#include "arch/ecs/system.h"
#include "style_sheet.h"
#include "utils/event.h"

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

// class UIElementNew: protected SystemBase, protected utils::Transform2f {
// public:
//     UIElementNew(): SystemBase(), utils::Transform2f(), _size(0, 0) {}
//     int width() const;
//     int height() const;
//     UIElementNew *parent() {
//         if (!_inputs.size())
//             return nullptr;
//         return dynamic_cast<UIElementNew *>(_inputs.at(0));
//     }
//     const Eigen::Vector2f &globalPosition() const { return _frame.origin(); }
//     const Eigen::Vector2f &localPosition() const { return _frame.localOrigin(); }
//     const Eigen::Vector2f &size() const { return _size; }
//     /// style sheet
//     StyleSheet &styleSheet() { return style_sheet; }
//     virtual void close() {

//     }
//     virtual ~UIElementNew() = default;
// protected:
//     template<typename T, typename...Args>
//     T *addChild(Args&&... args) {
//         children_to_add.push(std::make_unique<T>(std::forward<Args>(args)...));
//         T *ptr = dynamic_cast<T *>(children_to_add.back().get());
//         SystemBase::pushAction([ptr, this]() {
//             children_elem.emplace_back(std::move(children_to_add.front()));
//             children_to_add.pop();
//             _inputs.emplace_back(children_elem.back().get());
//             utils::Transform2f::addChild(ptr);
//         });
//         return ptr;
//     }
//     void closeChild(UIElementNew *elem) {
//         SystemBase::pushAction([elem, this]() {
//             auto it = utils::Transform2f::offset_map.find(elem);
//             if (it != utils::Transform2f::offset_map.end()) {
//                 utils::Transform2f::removeChild(elem);
//                 size_t offset = it->second;
//                 if (offset != children_elem.size() - 1) {
//                     std::swap(children_elem[offset], children_elem.back());
//                 }
//                 children_elem.pop_back();
//             }
//         });
//     }
//     void fixedUpdate() override {
//         emit(FixedUpdateEvent{});
//     }
//     void update() override {
//         pushStyleSheet();
//         begin();
//         end();
//         popStyleSheet();
//     }
//     virtual void pushStyleSheet();
//     virtual void popStyleSheet() = 0;
//     virtual void begin() = 0;
//     virtual void end() = 0;
//     StyleSheet style_sheet;
//     Eigen::Vector2f _size;
//     std::vector<std::unique_ptr<UIElementNew>> children_elem;
//     std::queue<std::unique_ptr<UIElementNew>> children_to_add;
// };

} // namespace vernon

#endif
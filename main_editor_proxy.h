#ifndef OPERATION_PROXY_H
#define OPERATION_PROXY_H

#include "Scene.h"
#include <functional>
#include <thread>
#include <unordered_map>

namespace Vernon {

enum MainEditorState : int {
    NormalEditMode,
    StrokeEditMode,
    ObjectSelectMode,
    VertexSelectMode,
    EdgeSelectMode,
    FaceSelectMode,
};

enum MainEditorAction { SelectVertex, SelectEdge, SelectFace, SelectStroke };

enum DeviceAction : uint32_t { MousePress, MouseMove, MouseRelease, KeyPress, KeyRelease, WheelMove, ActionTrigger };

struct EnumClassHash {
    template <typename T> std::size_t operator()(T t) const { return static_cast<std::size_t>(t); }
};

struct InputEvent {
    uint64_t encoding;
};

struct VernonMouseEvent : public InputEvent {
    VernonMouseEvent(Qt::KeyboardModifiers modifiers_, Qt::MouseButtons buttons_, DeviceAction action_)
        : modifiers(modifiers_), buttons(buttons_), action(action_) {
        encoding = (static_cast<uint64_t>(modifiers) << 32) | static_cast<uint64_t>(action) << 32 | buttons_;
    }
    Qt::KeyboardModifiers modifiers;
    Qt::MouseButtons buttons;
    DeviceAction action;
};

struct VernonKeyboardEvent : public InputEvent {
    VernonKeyboardEvent(Qt::KeyboardModifiers modifiers_, int key_, DeviceAction action_)
        : modifiers(modifiers_), key(key_), action(action_) {
        encoding = (static_cast<uint64_t>(modifiers) << 32) | static_cast<uint64_t>(action_) << 32 | key;
    }
    Qt::KeyboardModifiers modifiers;
    int key;
    DeviceAction action;
};

struct VernonWheelEvent : public InputEvent {
    VernonWheelEvent() { encoding = static_cast<uint64_t>(WheelMove) << 32; }
};

struct VernonCommandEvent : public InputEvent {
    VernonCommandEvent(uint32_t cmd_offset) : cmd_id(cmd_offset) {
        encoding = static_cast<uint64_t>(ActionTrigger + cmd_offset) << 32;
    }
    uint32_t cmd_id;
};

template <typename... Args> struct Transition {
    Transition() {}
    void insertTransition(const InputEvent &event, MainEditorState next_state, std::function<bool(Args...)> guard) {
        transition_action[event.encoding] = guard;
        transition_state[event.encoding] = next_state;
    }
    std::unordered_map<uint64_t, std::function<bool(Args...)>> transition_action;
    std::unordered_map<uint64_t, MainEditorState> transition_state;
};

template <typename... Args> class MainEditorFSM {
    using TransitionTable = std::unordered_map<MainEditorState, Transition<Args...>, EnumClassHash>;

public:
    static MainEditorFSM &instance() {
        static MainEditorFSM fsm;
        return fsm;
    }
    void transition(MainEditorState current_state, const InputEvent &event, MainEditorState next_state,
                    std::function<bool(Args...)> guard) {
        transition_table[current_state].insertTransition(event, next_state, guard);
    }
    MainEditorState step(MainEditorState fsm_state, const InputEvent &event, Args... args) {
        if (transition_table[fsm_state].transition_action[event.encoding](args...))
            return transition_table[fsm_state].transition_state[event.encoding];
        else
            return fsm_state;
    }

private:
    MainEditorFSM() {}
    TransitionTable transition_table;
};

class MainEditorProxy {
public:
    MainEditorProxy(QOpenGLWidget *w = nullptr);
    void setProxy(QOpenGLWidget *w);
    void initScene();
    void render();
    void cursorMoveHandle(VernonVector2 &screen_move);
    void activeStroke(StrokeType type);
    void rollBack();
    template <typename... Args> void step(const InputEvent &event, Args... args) {
        cur_state = MainEditorFSM<Args...>::instance().step(cur_state, event, args...);
    }
    template <typename... Args, typename T>
    MainEditorProxy &transition(MainEditorState current_state, const InputEvent &event, MainEditorState next_state,
                                T &&guard) {
        MainEditorFSM<Args...>::instance().transition(current_state, event, next_state, std::forward<T>(guard));
        return *this;
    }
    ~MainEditorProxy();

private:
    bool rayIntersection(const Ray &ray);
    inline int width() { return window->width(); }
    inline int height() { return window->height(); }
    QOpenGLWidget *window;
    MainEditorState cur_state;
    std::unique_ptr<Scene> scene;
    std::unique_ptr<Stroke> active_stroke;
    std::unordered_set<int> selected_objs;
};

} // namespace Vernon

#endif

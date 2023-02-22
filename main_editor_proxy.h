#ifndef OPERATION_PROXY_H
#define OPERATION_PROXY_H

#include "Scene.h"
#include <functional>
#include <thread>
#include <unordered_map>

namespace Vernon {

enum MainEditorState : int {
    NormalEdit,
    StrokeEdit,
    SelectedEdit,
};

enum MainEditorAction { SelectVertex, SelectEdge, SelectFace, SelectStroke };

struct EnumClassHash {
    template <typename T> std::size_t operator()(T t) const { return static_cast<std::size_t>(t); }
};

struct MouseEventEncode {
    Qt::KeyboardModifiers modifiers;
    Qt::MouseButtons buttons;
};
struct InputEvent {
    int encoding;
};

template <typename... Args> struct Transition {
    Transition() {}
    void insertTransition(const InputEvent &event, MainEditorState next_state, std::function<bool(Args...)> guard) {
        transition_action[event.encoding] = guard;
        transition_state[event.encoding] = next_state;
    }
    std::unordered_map<int, std::function<bool(Args...)>> transition_action;
    std::unordered_map<int, MainEditorState> transition_state;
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
    void step(const InputEvent &event, Args... args) {
        if (transition_table[fsm_state].transition_action[event.encoding](args...))
            fsm_state = transition_table[fsm_state].transition_state[event.encoding];
    }
    TransitionTable transition_table;
    MainEditorState fsm_state;
};

class MainEditorProxy {
public:
    MainEditorProxy();
    MainEditorProxy(QOpenGLWidget *w);
    void setProxy(QOpenGLWidget *w);
    void respondMouseOperation(Qt::KeyboardModifiers modifiers, Qt::MouseButtons buttons, const VernonVector2 &pos);
    void respondKeyboardOperation(Qt::KeyboardModifiers modifiers, int key);
    void initScene();
    void render();
    void cursorMoveHandle(VernonVector2 &screen_move);
    void activeStroke(StrokeType type);
    void rollBack();
    template <typename... Args> void step(const InputEvent &event, Args... args) {
        MainEditorFSM<Args...>::instance().step(event, args...);
    }
    template <typename... Args, typename T>
    MainEditorProxy &transition(MainEditorState current_state, const InputEvent &event, MainEditorState next_state,
                                T &&guard) {
        MainEditorFSM<Args...>::instance().transition(current_state, event, next_state, std::forward<T>(guard));
        return *this;
    }
    ~MainEditorProxy();

private:
    void waitForUpdate();
    inline int width() { return window->width(); }
    inline int height() { return window->height(); }
    QOpenGLWidget *window;

    std::unique_ptr<Scene> scene;
    std::unique_ptr<Stroke> active_stroke;

    bool is_run;
};

} // namespace Vernon

#endif

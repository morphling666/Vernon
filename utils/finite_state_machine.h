#ifndef FINITE_STATE_MACHINE
#define FINITE_STATE_MACHINE

#include <functional>
#include <unordered_map>

namespace Vernon {

struct EnumClassHash {
    template <typename T> std::size_t operator()(T t) const { return static_cast<std::size_t>(t); }
};

struct InputEvent {
    int encoding;
};

template <typename StateType, typename... Args> struct Transition {
    Transition() {}
    void insertTransition(const InputEvent &event, StateType next_state, std::function<bool(Args...)> guard) {
        transition_action[event.encoding] = guard;
        transition_state[event.encoding] = next_state;
    }
    std::unordered_map<int, std::function<bool(Args...)>> transition_action;
    std::unordered_map<int, StateType> transition_state;
};

template <typename StateType, typename... Args> class FiniteStateMachine {
    using TransitionTable = std::unordered_map<StateType, Transition<StateType, Args...>, EnumClassHash>;

public:
    static FiniteStateMachine &instance() {
        static FiniteStateMachine fsm;
        return fsm;
    }
    void transition(StateType current_state, const InputEvent &event, StateType next_state,
                    std::function<bool(Args...)> guard) {
        transition_table[current_state].insertTransition(event, next_state, guard);
    }
    void step(const InputEvent &event, Args... args) {
        if (transition_table[fsm_state].transition_action[event.encoding](args...))
            fsm_state = transition_table[fsm_state].transition_state[event.encoding];
    }
    TransitionTable transition_table;
    StateType fsm_state;
};

} // namespace Vernon

#endif

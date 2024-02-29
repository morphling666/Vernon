#ifndef FINITE_STATE_MACHINE
#define FINITE_STATE_MACHINE

#include <functional>
#include <unordered_map>

namespace Vernon {

struct EnumClassHash {
    template <typename T> std::size_t operator()(T t) const { return static_cast<std::size_t>(t); }
};

struct Event {
    uint64_t encoding;
};

template <typename StateType, typename EventType> struct Transition {
    Transition() {}
    void insertTransition(const Event &event, StateType next_state, std::function<bool(const EventType &)> guard) {
        transition_action[event.encoding] = guard;
        transition_state[event.encoding] = next_state;
    }
    std::unordered_map<uint64_t, std::function<bool(const EventType &)>> transition_action;
    std::unordered_map<uint64_t, StateType> transition_state;
};

template <typename StateType, typename EventType> class TransitionTableStorage {
    using TransitionTable = std::unordered_map<StateType, Transition<StateType, EventType>, EnumClassHash>;

public:
    static TransitionTableStorage &instance() {
        static TransitionTableStorage stg;
        return stg;
    }
    void transition(StateType current_state, const EventType &event, StateType next_state,
                    std::function<bool(const EventType &)> guard) {
        transition_table[current_state].insertTransition(event, next_state, guard);
    }
    StateType step(StateType fsm_state, const EventType &event) {
        if (transition_table[fsm_state].transition_action.find(event.encoding) ==
            transition_table[fsm_state].transition_action.end()) {
            return fsm_state;
        }
        if (transition_table[fsm_state].transition_action[event.encoding](event))
            return transition_table[fsm_state].transition_state[event.encoding];
        else
            return fsm_state;
    }

private:
    TransitionTableStorage() {}
    TransitionTable transition_table;
};

template <typename StateType> class FiniteStateMachine {
public:
    FiniteStateMachine() {}
    FiniteStateMachine(StateType init_state) : cur_state(init_state) {}
    template <typename EventType, typename T>
    FiniteStateMachine &transition(StateType current_state, const EventType &event, StateType next_state, T &&guard) {
        TransitionTableStorage<StateType, EventType>::instance().transition(current_state, event, next_state,
                                                                            std::forward<T>(guard));
        return *this;
    }
    template <typename EventType> void step(const EventType &event) {
        cur_state = TransitionTableStorage<StateType, EventType>::instance().step(cur_state, event);
    }

protected:
    StateType cur_state;
};

} // namespace Vernon

#endif

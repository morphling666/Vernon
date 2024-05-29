#ifndef FINITE_STATE_MACHINE
#define FINITE_STATE_MACHINE

#include <any>
#include <functional>
#include <unordered_map>

namespace Vernon {

struct EnumClassHash {
    template <typename T> std::size_t operator()(T t) const { return static_cast<std::size_t>(t); }
};

struct Event {
    uint64_t encoding;
};

// template <typename StateType, typename EventType> struct Transition {
//     Transition() {}
//     void insertTransition(const Event &event, StateType next_state, std::function<bool(const EventType &)> guard) {
//         transition_action[event.encoding] = guard;
//         transition_state[event.encoding] = next_state;
//     }
//     std::unordered_map<uint64_t, std::function<bool(const EventType &)>> transition_action;
//     std::unordered_map<uint64_t, StateType> transition_state;
// };

// template <typename StateType, typename EventType> class TransitionTableStorage {
//     using TransitionTable = std::unordered_map<StateType, Transition<StateType, EventType>, EnumClassHash>;

// public:
//     static TransitionTableStorage &instance() {
//         static TransitionTableStorage stg;
//         return stg;
//     }
//     void transition(StateType current_state, const EventType &event, StateType next_state,
//                     std::function<bool(const EventType &)> guard) {
//         transition_table[current_state].insertTransition(event, next_state, guard);
//     }
//     StateType step(StateType fsm_state, const EventType &event) {
//         if (transition_table[fsm_state].transition_action.find(event.encoding) ==
//             transition_table[fsm_state].transition_action.end()) {
//             return fsm_state;
//         }
//         if (transition_table[fsm_state].transition_action[event.encoding](event))
//             return transition_table[fsm_state].transition_state[event.encoding];
//         else
//             return fsm_state;
//     }

// private:
//     TransitionTableStorage() {}
//     TransitionTable transition_table;
// };

// template <typename StateType> class FiniteStateMachine {
// public:
//     FiniteStateMachine() {}
//     FiniteStateMachine(StateType init_state) : cur_state(init_state) {}
//     template <typename EventType, typename T>
//     FiniteStateMachine &transition(StateType current_state, const EventType &event, StateType next_state, T &&guard)
//     {
//         TransitionTableStorage<StateType, EventType>::instance().transition(current_state, event, next_state,
//                                                                             std::forward<T>(guard));
//         return *this;
//     }
//     template <typename EventType> void step(const EventType &event) {
//         cur_state = TransitionTableStorage<StateType, EventType>::instance().step(cur_state, event);
//     }

// protected:
//     StateType cur_state;
// };
template <typename StateType> struct Transition {
    Transition() {}
    template <typename EventType>
    void insertTransition(std::function<void()> enter, std::function<StateType(const std::any &)> trans,
                          std::function<void()> exit) {
        size_t hash_id = typeid(EventType).hash_code();
        enter_action[hash_id] = enter;
        transition_action[hash_id] = trans;
        exit_action[hash_id] = exit;
    }
    std::unordered_map<size_t, std::function<void()>> enter_action;
    std::unordered_map<size_t, std::function<StateType(const std::any &)>> transition_action;
    std::unordered_map<size_t, std::function<void()>> exit_action;
};

template <typename StateType> class TransitionTableStorage {
    using TransitionTable = std::unordered_map<StateType, Transition<StateType>, EnumClassHash>;

public:
    TransitionTableStorage() {}
    template <typename EventType>
    void transition(StateType current_state, std::function<void()> enter,
                    std::function<StateType(const std::any &)> trans, std::function<void()> exit) {
        transition_table[current_state].template insertTransition<EventType>(enter, trans, exit);
    }
    template <typename EventType> StateType step(StateType fsm_state, const EventType &event) {
        size_t hash_id = typeid(EventType).hash_code();
        // no such event, no state change
        if (!transition_table[fsm_state].transition_action.count(hash_id)) {
            return fsm_state;
        }
        // enter call
        transition_table[fsm_state].enter_action[hash_id]();
        // transition call
        StateType next_state = transition_table[fsm_state].transition_action[hash_id](event);
        // exit call
        transition_table[fsm_state].exit_action[hash_id]();
        return next_state;
    }

private:
    TransitionTable transition_table;
};

template <typename StateType> class FiniteStateMachine {
public:
    FiniteStateMachine() {}
    FiniteStateMachine(StateType init_state) : cur_state(init_state) {}
    template <typename EventType>
    FiniteStateMachine &transition(StateType current_state, std::function<void()> enter,
                                   std::function<StateType(const EventType &)> trans, std::function<void()> exit) {
        storage.template transition<EventType>(
            current_state, enter,
            [trans](const std::any &event) { return trans(std::any_cast<const EventType &>(event)); }, exit);
        return *this;
    }
    template <typename EventType>
    FiniteStateMachine &transition(StateType current_state, std::function<StateType(const EventType &)> trans) {
        storage.template transition<EventType>(
            current_state, []() {},
            [trans](const std::any &event) { return trans(std::any_cast<const EventType &>(event)); }, []() {});
        return *this;
    }
    template <typename EventType> void step(const EventType &event) { cur_state = storage.step(cur_state, event); }
    StateType currentState() const { return cur_state; }

protected:
    StateType cur_state;
    TransitionTableStorage<StateType> storage;
};

} // namespace Vernon

#endif

#ifndef MEMENTO_H
#define MEMENTO_H

#include <deque>
#include <functional>
#include <stack>
#include <string>

namespace Vernon {

struct Action {
    Action() {}
    Action(std::function<void()> undo_act, std::function<void()> revert_act, std::function<void()> redo_act)
        : undo_action(undo_act), revert_action(revert_act), redo_action(redo_act) {}
    std::function<void()> undo_action;
    std::function<void()> revert_action;
    std::function<void()> redo_action;
};

class CareTaker {
public:
    CareTaker(size_t entries = 100) : max_entry(entries) {}
    void push(const Action &action) {
        if (undo_queue.size() == max_entry) {
            undo_queue.pop_front();
        }
        undo_queue.push_back(action);
        if (action.redo_action) {
            if (!redo_queue.empty())
                redo_queue.pop_front();
            redo_queue.push_back(action);
        }
    }
    void undo() {
        if (!undo_queue.empty()) {
            Action &action = undo_queue.back();
            undo_queue.pop_back();
            if (!redo_queue.empty())
                redo_queue.pop_front();
            if (action.undo_action) {
                action.undo_action();
            }
            if (action.revert_action) {
                revert_queue.push_back(action);
            }
        }
    }
    void revert() {
        if (!revert_queue.empty()) {
            Action &action = revert_queue.back();
            revert_queue.pop_back();
            action.revert_action();
            if (action.undo_action) {
                undo_queue.push_back(action);
            }
        }
    }
    void redo() {
        if (!redo_queue.empty()) {
            Action &action = redo_queue.back();
            if (action.redo_action) {
                action.redo_action();
            }
            if (action.undo_action) {
                undo_queue.push_back(action);
            }
        }
    }

protected:
    size_t max_entry;
    std::deque<Action> undo_queue;
    std::deque<Action> revert_queue;
    std::deque<Action> redo_queue;
};

} // namespace Vernon

#endif

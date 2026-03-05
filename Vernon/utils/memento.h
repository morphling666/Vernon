#ifndef MEMENTO_H
#define MEMENTO_H

#include <deque>
#include <functional>

namespace vernon {

struct Action {
    // cancel the action
    std::function<void()> undo_action;
    // if undo happen, revert the undo
    std::function<void()> revert_action;
    // repeat the action
    std::function<void()> redo_action;
};

class Memento {
public:
    Memento(size_t entries = 100) : max_entry_(entries) {}
    void push(const Action &action) {
        if (undo_queue_.size() == max_entry_) {
            undo_queue_.pop_front();
        }
        undo_queue_.push_back(action);
        // clear redo queue
        redo_queue_.clear();
        if (action.redo_action) {
            redo_queue_.push_back(action);
        }
    }
    void undo() {
        if (!undo_queue_.empty()) {
            Action action = undo_queue_.back();
            undo_queue_.pop_back();
            // clear redo queue
            redo_queue_.clear();
            // undo
            if (action.undo_action) {
                action.undo_action();
            }
            // push the revert action to redo queue
            if (action.revert_action) {
                revert_queue_.push_back(action);
            }
        }
    }
    void redo() {
        // redo latest action
        if (!redo_queue_.empty()) {
            Action action = redo_queue_.back();
            if (action.redo_action) {
                action.redo_action();
            }
            if (action.undo_action) {
                undo_queue_.push_back(action);
            }
        }
        // revert the latest action
        revert();
    }

private:
    void revert() {
        if (!revert_queue_.empty()) {
            Action action = revert_queue_.back();
            revert_queue_.pop_back();
            action.revert_action();
            if (action.undo_action) {
                undo_queue_.push_back(action);
            }
        }
    }
    size_t max_entry_;
    std::deque<Action> undo_queue_;
    std::deque<Action> redo_queue_;
    std::deque<Action> revert_queue_;
};

} // namespace vernon

#endif

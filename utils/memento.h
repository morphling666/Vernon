#ifndef MEMENTO_H
#define MEMENTO_H

#include <deque>
#include <string>

namespace Vernon {

class CareTaker {
public:
    CareTaker(size_t entries = 10) : max_entry(entries) {}
    void push(std::string &s) {
        if (saved_states.size() == max_entry)
            saved_states.pop_front();
        saved_states.push_back(s);
    }
    std::string pop() {
        std::string &state = saved_states.back();
        saved_states.pop_back();
        return state;
    }

protected:
    size_t max_entry;
    std::deque<std::string> saved_states;
};

} // namespace Vernon

#endif

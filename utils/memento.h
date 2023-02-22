#ifndef MEMENTO_H
#define MEMENTO_H

#include <deque>
#include <string>

namespace Vernon {

class Memento {
public:
    Memento(std::string state) { s = state; }
    std::string getSavedState() { return s; }
    std::string s;
};

class Originator {
public:
    std::string state;
    // The class could also contain additional data that is not part of the
    // state saved in the memento..

    void set(std::string state) { state = state; }

    Memento *saveToMemento() { return new Memento(state); }

    void restoreFromMemento(Memento *memento) { state = memento->getSavedState(); }
};

class CareTaker {
    std::deque<Memento *> saved_states;
    CareTaker() {}
    void createMemento(Originator &orig) { saved_states.emplace_back(orig.saveToMemento()); }
    void restoreFromMemento(Originator &orig) { orig.restoreFromMemento(saved_states.front()); }
};

} // namespace Vernon

#endif

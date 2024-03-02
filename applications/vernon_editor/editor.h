#ifndef EDITOR_H
#define EDITOR_H

#include "arch/ui_system/application.h"
#include "utils/fsm.h"

namespace Vernon {

enum class EditorState {};
class Editor: public Application {
public:
    Editor(const std::string &name);
protected:
    FiniteStateMachine<EditorState> fsm;
};

}


#endif
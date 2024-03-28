#ifndef DESIGNER_H
#define DESIGNER_H

#include "arch/ui_system/application.h"
#include "utils/fsm.h"

namespace Vernon {

enum class DesignerState {};
class Designer: public Window {
public:
    Designer();
protected:
    FiniteStateMachine<DesignerState> fsm;
};

}


#endif
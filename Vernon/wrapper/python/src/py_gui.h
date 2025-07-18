#ifndef VERNON_PYTHON_GUI_H
#define VERNON_PYTHON_GUI_H

#include "arch/ui_system/gui.h"

namespace vernon {

class PyGUI {
public:
    PyGUI(int width, int height);
    bool shouldClose() const;
    void update();
    void postUpdate();

private:
    GUI gui_;
};

} // namespace vernon

#endif
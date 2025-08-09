#ifndef VERNON_PYTHON_GUI_H
#define VERNON_PYTHON_GUI_H

#include "arch/ui_system/gui.h"

namespace vernon {

class PyGUI {
public:
    PyGUI(int width, int height);
    UIElementHandle buildWindow(std::string name);
    UIElementHandle buildText(std::string content);
    void addChild(UIElementHandle parent, UIElementHandle child);
    bool shouldClose() const;
    void update();
    void postUpdate();
    GUI &getGUI();

private:
    GUI gui_;
};

} // namespace vernon

#endif
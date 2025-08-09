#ifndef VERNON_PYTHON_SCENE_H
#define VERNON_PYTHON_SCENE_H

#include "py_gui.h"
#include "py_object.h"
#include "scene/scene.h"

namespace vernon {

class PyScene {
public:
    PyScene(std::string name, PyGUI *py_gui);
    void addObject(vernon::PyObject *obj);
    void render();

private:
    void setupScene();
    void setupUI(GUI &gui);
    Scene scene_;
};

} // namespace vernon

#endif
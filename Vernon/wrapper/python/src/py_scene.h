#ifndef VERNON_PYTHON_SCENE_H
#define VERNON_PYTHON_SCENE_H

#include "py_camera.h"
#include "py_gui.h"
#include "py_object.h"
#include "scene/scene.h"
#include "scene/scene_viewport.h"

#include <memory>
#include <string>

namespace vernon {

class PyScene {
public:
    PyScene(std::string name, PyGUI *py_gui);
    ~PyScene();
    void addObject(PyObject *obj);
    void addCamera(PyCamera *camera);
    void render();
    Scene &getScene() { return scene_; }

private:
    void setupScene();
    void setupUI(GUI &gui);
    Scene scene_;
    // Declared after the scene, which it draws, so that it is destroyed first.
    std::unique_ptr<SceneViewport> viewport_;
};

} // namespace vernon

#endif

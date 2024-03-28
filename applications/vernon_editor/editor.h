#ifndef EDITOR_H
#define EDITOR_H

#include "arch/ui_system/application.h"
#include "utils/fsm.h"
#include "scene.h"
#include "tinyxml2.h"

namespace Vernon {

enum class EditorState {};
class Scene;
class Editor: public Application {
public:
    Editor(const std::string &name);
    void sceneSetup(OpenGLWindow *window);
    void initNodeWindow(UIElementHandle node_handle);
    void compile();
protected:
    std::unique_ptr<Scene> scene;
    FiniteStateMachine<EditorState> fsm;
    tinyxml2::XMLDocument doc;
};

}


#endif
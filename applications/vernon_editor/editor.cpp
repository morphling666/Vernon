#include "editor.h"

namespace Vernon {


Editor::Editor(const std::string &name): Application(name, 1280, 640) {
    UIElementHandle dock_handle = buildElement(std::make_shared<DockWindow>());
    UIElementHandle display_handle = buildElement(std::make_shared<OpenGLWindow>("display"), dock_handle);
    UIElementHandle asserts_handle = buildElement(std::make_shared<Window>("asserts"), dock_handle);
    UIElementHandle property_handle = buildElement(std::make_shared<Window>("property"), dock_handle);
    UIElementHandle hierarchy_handle = buildElement(std::make_shared<Window>("hierarchy"), dock_handle);
    UIElementHandle node_handle = buildElement(std::make_shared<Window>("node"), dock_handle);

    getElement<OpenGLWindow>(display_handle)->loadImage("/Users/yuanxinyu/Vernon/applications/vernon_editor/crate_1.jpg");
}


}
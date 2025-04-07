#include "module_lib.h"
#include "arch/ui_system/widget.h"
#include "robotics/robot.h"
#include "robotics/urdf_loader.h"

namespace vernon {

UIElement *createUIModuleImpl(Object *obj, UIElement *parent) {
    auto widget = std::make_shared<Widget>("Object");
    return widget.get();
}

UIElement *createUIModuleImpl(ObjectGroup *group, UIElement *parent) {
    auto widget = std::make_shared<Widget>("Group");
    return widget.get();
}

UIElement *createUIModuleImpl(robotics::Robot *robot, UIElement *parent) {
    auto widget = std::make_shared<Widget>("Robot");
    return widget.get();
}

EditorModuleLibrary::EditorModuleLibrary() {
    registerModule<Object>([](Object *obj, UIElement *parent) { return createUIModuleImpl(obj, parent); });
    registerModule<ObjectGroup>(
        [](ObjectGroup *group, UIElement *parent) { return createUIModuleImpl(group, parent); });
    registerModule<robotics::Robot>(
        [](robotics::Robot *robot, UIElement *parent) { return createUIModuleImpl(robot, parent); });
}

} // namespace vernon
#ifndef VERNON_EDITOR_ROBOT_NODE_H
#define VERNON_EDITOR_ROBOT_NODE_H

#include "arch/ui_system/widget.h"
#include "editor/module_lib.h"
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

} // namespace vernon

#endif
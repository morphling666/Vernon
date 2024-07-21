#pragma once
#ifndef SCENE_WRAPPER_H
#define SCENE_WRAPPER_H

#include "common.h"

namespace Vernon {

class ObjectWrapper;
class SceneWrapper {
public:
    SceneWrapper();
    size_t add_object(const std::unique_ptr<ObjectWrapper> &object) const;

private:
    class SceneWrapperImpl;
    std::shared_ptr<SceneWrapperImpl> _impl;
};

std::unique_ptr<SceneWrapper> new_scene();

} // namespace Vernon
#endif
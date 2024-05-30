#include "scene_wrapper.h"
#include "object_wrapper.h"
#include "scene/scene.h"

namespace Vernon {

class SceneWrapper::SceneWrapperImpl {
public:
    SceneWrapperImpl() {}
    Scene scene;
};

SceneWrapper::SceneWrapper() : _impl(std::make_shared<SceneWrapper::SceneWrapperImpl>()) {}

size_t SceneWrapper::add_object(const std::unique_ptr<ObjectWrapper> &object) const {
    _impl->scene.addObject(object->get_object());
    return 0;
}

std::unique_ptr<SceneWrapper> new_scene() { return std::make_unique<SceneWrapper>(); }

} // namespace Vernon
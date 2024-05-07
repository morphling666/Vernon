#include "scene_wrapper.h"
#include "scene.h"

namespace Vernon {

class SceneWrapper::SceneWrapperImpl {
public:
    SceneWrapperImpl() {}
    Scene scene;
};

SceneWrapper::SceneWrapper() : _impl(std::make_shared<SceneWrapper::SceneWrapperImpl>()) {}

std::unique_ptr<SceneWrapper> new_scene() { return std::make_unique<SceneWrapper>(); }

} // namespace Vernon
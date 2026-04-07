#ifndef VERNON_SCENE_SYSTEM_H
#define VERNON_SCENE_SYSTEM_H

#include "arch/ecs/system.h"
#include "scene/scene.h"

namespace vernon {

class SceneSystem : public SystemBase {
public:
    SceneSystem(std::string name = "");
    void fixedUpdate() override;
    void update() override;
    Scene &getScene();

private:
    void setupScene();
    Scene scene_;
};

} // namespace vernon

#endif